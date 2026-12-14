# UtilityFunctions.py
import socket
import struct
import threading
import time
import traci


class SumoSimulationStepInfo:
    time = 0
    trafficLightList = list()
    vehicleList = list()
    # message = "no message"
    tlsList = list()  
    # personalList = list()

    def __init__(self, _time, _vehicleList, _junctionList):
        self.time = _time
        self.vehicleList = _vehicleList
        self.junctionList = _junctionList

    def getVehicleInfo(self, id):
        for veh in self.vehicleList:
            if veh["id"]==id:
                return veh

class TrafficLight:
    state = ""
    def __init__(self, _state):
        self.state = _state

class Junction:
    id = 0
    pos = [0,0]
    phase = 0
    state = ""
    armPos = [[0,0]]

    def __init__(self,_id,_pos,_phase,_state,_armpos):
        self.id = _id
        self.pos = _pos
        self.phase = _phase
        self.state = _state
        self.armPos = _armpos

class SumoVehicle:
    id = ""
    positionX = 0
    positionY = 0
    rotation = 0
    speed = 0
    signals = None
    vehicleType = ""
    lookaheadPosX = 0
    lookaheadPosY = 0
    stopState = 0
    isInsideVehicle = False
    referencePathX = []
    referencePathY = []

    def __init__(self, _id, _pos, _rot, _speed, _signals, _vehType,_lookaheadPos, _stopState, _isInsideVehicle, _referencePath=None):
        self.id = _id
        self.positionX = _pos[0]
        self.positionY = _pos[1]
        self.rotation = _rot
        self.speed = _speed
        self.signals = _signals
        self.vehicleType = _vehType
        self.lookaheadPosX = _lookaheadPos[0]
        self.lookaheadPosY = _lookaheadPos[1]
        self.stopState = _stopState
        self.isInsideVehicle = _isInsideVehicle
        # flat arrays so Unity's JsonUtility can deserialize them (float() strips numpy types)
        _referencePath = _referencePath or []
        self.referencePathX = [float(p[0]) for p in _referencePath]
        self.referencePathY = [float(p[1]) for p in _referencePath]

# Message framing: every message in both directions is a 4-byte big-endian
# unsigned length followed by that many bytes of UTF-8 payload.
# Must match SocketConnector.cs on the Unity side.
FRAME_HEADER = struct.Struct("!I")
MAX_FRAME_SIZE = 64 * 1024 * 1024  # sanity limit; a larger length means the stream is out of sync


def send_frame(conn, text):
    payload = text.encode("UTF-8")
    conn.sendall(FRAME_HEADER.pack(len(payload)) + payload)


def _recv_exact(conn, n):
    """Reads exactly n bytes. Returns None if the peer closed the connection."""
    buf = bytearray(n)
    view = memoryview(buf)
    received = 0
    while received < n:
        count = conn.recv_into(view[received:], n - received)
        if count == 0:
            return None
        received += count
    return bytes(buf)


def recv_frame(conn):
    """Reads one framed message. Returns None if the peer closed the connection."""
    header = _recv_exact(conn, FRAME_HEADER.size)
    if header is None:
        return None
    (length,) = FRAME_HEADER.unpack(header)
    if length > MAX_FRAME_SIZE:
        raise OSError(f"Frame length {length} exceeds limit, stream out of sync")
    payload = _recv_exact(conn, length)
    if payload is None:
        return None
    return payload.decode("UTF-8", errors="replace")


class SocketServerSimple:
    HOST = "127.0.0.1"
    PORT = 25001

    messageToSend = ""
    messageReceived = ""
    messageSize = 1024

    delta = 0.5
    nrOfConnection = 0
    conn = None  # Initialized to None

    def __init__(self, ip=HOST, port=PORT, delta=0.015, nrListeners=1, messageSize=1024):
        self.PORT = port
        self.HOST = ip
        self.delta = delta
        self.nrListeners = nrListeners
        self.messageSize = messageSize
        # Set when the server should shut down: Unity disconnected, the simulation
        # ended, or the user pressed Ctrl+C. Both threads check it.
        self.stop_event = threading.Event()

    def is_connected(self):
        return self.conn is not None

    def is_stopped(self):
        return self.stop_event.is_set()

    def stop(self):
        """Ask the server to shut down. Safe to call from any thread, more than once."""
        self.stop_event.set()
        conn = self.conn
        if conn is not None:
            # unblocks a recv() waiting in the server thread
            try:
                conn.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass

    def start(self):
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        conn = None
        try:
            try:
                sock.bind((self.HOST,self.PORT))
            except OSError as e:
                print(f"Could not bind {self.HOST}:{self.PORT}: {e}")
                return

            sock.listen(self.nrListeners)

            # accept() with a timeout so a stop request is noticed while waiting for Unity
            sock.settimeout(0.5)
            while not self.stop_event.is_set():
                try:
                    conn, address = sock.accept()
                    break
                except socket.timeout:
                    continue
            if conn is None:
                return
            conn.settimeout(None)  # lockstep send/recv below is blocking
            self.conn = conn
            print("Connection from: " + str(address))

            while not self.stop_event.is_set():
                # Send Data
                send_frame(conn, self.messageToSend)

                # Receive Data; None means Unity closed the connection
                receivedData = recv_frame(conn)
                if receivedData is None:
                    print("Unity disconnected.")
                    break
                self.messageReceived = receivedData
                time.sleep(self.delta)
        except OSError as e:
            # connection reset / aborted by Unity, or shutdown() from stop()
            if not self.stop_event.is_set():
                print(f"Connection to Unity lost: {e}")
        finally:
            if conn is not None:
                conn.close()
            sock.close()
            # make sure the simulation thread ends too
            self.stop_event.set()

