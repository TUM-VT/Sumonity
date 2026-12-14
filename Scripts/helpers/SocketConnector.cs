using System;
using System.Collections;
using System.Collections.Generic;
using UnityEngine;

using System.Threading;
using System.Net;
using System.Net.Sockets;
using System.Text;

namespace tumvt.sumounity
{
    public class SocketConnector
    {

        public string connectionIP = "127.0.0.1";
        public int connectionPort = 25001;

        public string messageReceived { get; set; }
        public string messageToSend { get; set; }


        Thread _socketThread;
        IPAddress localAdd;
        TcpListener listener;
        TcpClient client;
        NetworkStream networkStream;
        bool isRunning;

        public SocketConnector()
        {
            connectionIP = "127.0.0.1";
            connectionPort = 25001;
        }

        public SocketConnector(string ipAdress, int port)
        {
            connectionIP = ipAdress;
            connectionPort = port;
        }


        public void Start()
        {
            // Initialize Thread

            ThreadStart threadStart = new ThreadStart(GetInfo);
            _socketThread = new Thread(threadStart);
            _socketThread.Start();

        }

        public void Close()
        {
            _socketThread.Abort();
        }

        void GetInfo()
        {
            Thread.Sleep(1000); 
            client = new TcpClient();
            client.Connect(connectionIP, connectionPort);

            networkStream = client.GetStream();

            isRunning = true;
            try
            {
                while (isRunning)
                {
                    SendAndReceiveData();
                }
            }
            catch (System.IO.IOException ex)
            {
                // SUMO closed the connection or the stream is out of sync
                Debug.LogWarning("Connection to SUMO closed: " + ex.Message);
            }
            finally
            {
                isRunning = false;
                client.Close();
            }
        }

        // ======================
        //    Message Framing
        // ======================
        // Every message in both directions is a 4-byte big-endian unsigned length
        // followed by that many bytes of UTF-8 payload.
        // Must match send_frame/recv_frame in SumoTraCI/include/UtilityFunctions.py.
        const int MaxFrameSize = 64 * 1024 * 1024; // larger length means the stream is out of sync

        readonly byte[] _headerBuffer = new byte[4];
        byte[] _payloadBuffer = new byte[64 * 1024];

        void SendAndReceiveData()
        {
            // ======================
            //      Receive Data
            // ======================
            ReadExact(_headerBuffer, 4);
            int length = (_headerBuffer[0] << 24) | (_headerBuffer[1] << 16) | (_headerBuffer[2] << 8) | _headerBuffer[3];
            if (length < 0 || length > MaxFrameSize)
                throw new System.IO.IOException("Invalid frame length " + length + ", stream out of sync");

            if (_payloadBuffer.Length < length)
                _payloadBuffer = new byte[Math.Max(length, _payloadBuffer.Length * 2)];

            ReadExact(_payloadBuffer, length);
            messageReceived = Encoding.UTF8.GetString(_payloadBuffer, 0, length);

            // ======================
            //      Send Data
            // ======================
            string toSend = string.IsNullOrEmpty(messageToSend) ? "Empty Message" : messageToSend;
            byte[] payload = Encoding.UTF8.GetBytes(toSend);
            byte[] frame = new byte[4 + payload.Length];
            frame[0] = (byte)(payload.Length >> 24);
            frame[1] = (byte)(payload.Length >> 16);
            frame[2] = (byte)(payload.Length >> 8);
            frame[3] = (byte)payload.Length;
            Buffer.BlockCopy(payload, 0, frame, 4, payload.Length);
            networkStream.Write(frame, 0, frame.Length);
        }

        // Reads exactly count bytes; a single Read may return fewer.
        void ReadExact(byte[] buffer, int count)
        {
            int offset = 0;
            while (offset < count)
            {
                int read = networkStream.Read(buffer, offset, count - offset);
                if (read == 0)
                    throw new System.IO.IOException("Connection closed by SUMO");
                offset += read;
            }
        }
    }
}
