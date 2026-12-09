#!/usr/bin/env python3
"""MAVLink serial <-> TCP bridge for the Pixhawk's USB port SERIAL0 (if00), so the laptop's ground station can use the Pixhawk through the Pi.
Pure byte pass-through. The companion program uses the OTHER USB port (if02), so the two never collide.
SECURITY: this carries full control of the drone, so ONLY the IP addresses in --allow may connect (default: this laptop).
  python tools/mavbridge.py --allow 192.168.10.95"""
import argparse, glob, socket, sys, threading, time
import serial

ap = argparse.ArgumentParser()
ap.add_argument("--serial", default=(glob.glob("/dev/serial/by-id/*Pixhawk6C*if00") or ["/dev/ttyACM0"])[0])
ap.add_argument("--port", type=int, default=5760)
ap.add_argument("--allow", default="192.168.10.95,192.168.20.95,192.168.1.10,127.0.0.1", help="comma separated client IPs that may connect")
a = ap.parse_args()
allow = {x.strip() for x in a.allow.split(",") if x.strip()}

ser = serial.Serial(a.serial, 115200, timeout=0.05)
wlock = threading.Lock(); clients: list[socket.socket] = []; clock = threading.Lock()
print(f"bridge: {a.serial} <-> tcp 0.0.0.0:{a.port}, allowed clients {sorted(allow)}", flush=True)


def serial_to_clients():
    while True:
        try:
            d = ser.read(2048)
        except Exception as e:
            print("serial error", e, flush=True); time.sleep(1); continue
        if not d: continue
        with clock:
            for c in list(clients):
                try: c.sendall(d)
                except OSError:
                    clients.remove(c)


def client_to_serial(c, addr):
    try:
        while True:
            d = c.recv(2048)
            if not d: break
            with wlock: ser.write(d)
    except OSError:
        pass
    finally:
        with clock:
            if c in clients: clients.remove(c)
        c.close(); print("client left", addr, flush=True)


threading.Thread(target=serial_to_clients, daemon=True).start()
srv = socket.socket(); srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1); srv.bind(("0.0.0.0", a.port)); srv.listen(4)
while True:
    c, addr = srv.accept()
    if addr[0] not in allow:
        print("REFUSED", addr, flush=True); c.close(); continue
    c.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    with clock: clients.append(c)
    print("client connected", addr, flush=True)
    threading.Thread(target=client_to_serial, args=(c, addr), daemon=True).start()
