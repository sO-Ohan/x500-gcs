"""HTTP + WebSocket API for the X500 ground station."""
from __future__ import annotations

import asyncio
import glob
import json
import threading
import os
import time
import urllib.request
from pathlib import Path

from fastapi import Body, FastAPI, HTTPException, Query, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, JSONResponse, PlainTextResponse
from fastapi.staticfiles import StaticFiles

from . import profile as prof
from .autotune import AutoTuner
from .link import MODE_BY_NAME, link, list_ports

ROOT = Path(__file__).resolve().parents[2]
DIST = ROOT / "frontend" / "dist"
PDEF = ROOT / "backend" / "data" / "apm.pdef.json"

app = FastAPI(title="X500 GCS")

# ---- network access (phone / other laptops). This process can arm and spin motors, so the network is READ-ONLY by default:
#   GCS_HOST=0.0.0.0      listen on the network (default is localhost only)
#   GCS_LAN_KEY=<secret>  network clients must open  http://<ip>:8765/?key=<secret>  once (a cookie remembers it)
#   GCS_LAN_CONTROL=1     let network clients send commands too (leave OFF while the battery is connected)
LOCAL_HOSTS = {"127.0.0.1", "::1", "localhost"}
LAN_KEY = os.environ.get("GCS_LAN_KEY", "")
LAN_CONTROL = os.environ.get("GCS_LAN_CONTROL") == "1"


def _lan_key_ok(cookies, query) -> bool:
    return (not LAN_KEY) or cookies.get("gcs_key") == LAN_KEY or query.get("key") == LAN_KEY


@app.middleware("http")
async def lan_guard(request, call_next):
    host = request.client.host if request.client else ""
    if host in LOCAL_HOSTS:
        return await call_next(request)
    if not _lan_key_ok(request.cookies, request.query_params):
        return PlainTextResponse("access key required: open the address with ?key=...", status_code=401)
    if request.method not in ("GET", "HEAD", "OPTIONS") and not LAN_CONTROL:
        return JSONResponse({"detail": "read-only from the network (this is a view-only link)"}, status_code=403)
    resp = await call_next(request)
    if LAN_KEY and request.query_params.get("key") == LAN_KEY:
        resp.set_cookie("gcs_key", LAN_KEY, httponly=True, samesite="lax", max_age=30 * 86400)
    return resp
_meta: dict | None = None
MAX_TEST_PCT, MAX_TEST_SEC = 20.0, 10.0


def meta() -> dict:
    """Compact ArduCopter parameter metadata keyed by name."""
    global _meta
    if _meta is None:
        _meta = {}
        if PDEF.exists():
            raw = json.loads(PDEF.read_text())
            for group in raw.values():
                if not isinstance(group, dict):
                    continue
                for name, d in group.items():
                    if not isinstance(d, dict):
                        continue
                    e = {"name": d.get("DisplayName", ""), "desc": d.get("Description", ""), "units": d.get("Units", "")}
                    if "Range" in d: e["range"] = [d["Range"].get("low"), d["Range"].get("high")]
                    if "Values" in d: e["values"] = d["Values"]
                    if "Bitmask" in d: e["bitmask"] = d["Bitmask"]
                    if "Increment" in d: e["inc"] = d["Increment"]
                    if "RebootRequired" in d: e["reboot"] = d["RebootRequired"] == "True"
                    _meta[name] = e
    return _meta


def need_link():
    if not link.connected:
        raise HTTPException(409, "autopilot not connected")


@app.on_event("startup")
def _startup() -> None:
    from .link import _endpoints
    auto = next((e for e in _endpoints() if e.get("role") == "primary" and e.get("auto")), None)
    if auto and not os.environ.get("GCS_DEVICE"):               # the Pi bridge, with the SiK radio as automatic backup
        link.connect(auto["device"], int(auto.get("baud", 115200)))
        return
    dev = os.environ.get("GCS_DEVICE", "auto")
    if dev == "auto":
        cands = sorted(glob.glob("/dev/serial/by-id/*Pixhawk*if00")) or sorted(glob.glob("/dev/serial/by-id/*if00"))
        dev = cands[0] if cands else ""
    if dev:
        link.connect(dev)


# ---------------------------------------------------------------- connection
@app.get("/api/ports")
def ports():
    return list_ports()


@app.post("/api/connect")
def connect(body: dict = Body(...)):
    link.connect(body["device"], int(body.get("baud", 115200)))
    return {"ok": True}


@app.post("/api/disconnect")
def disconnect():
    link.disconnect()
    return {"ok": True}


# ---- Raspberry Pi health (companion/tools/pistat.py on the Pi, read-only) ----
PI = {"ok": False}


def _pi_host() -> str | None:
    h = os.environ.get("GCS_PI_HOST")
    if h:
        return h
    dev = link.device or ""
    if dev.startswith("tcp:"):
        return dev.split(":")[1]
    try:
        for e in json.loads((Path(__file__).resolve().parent.parent.parent / "profile" / "endpoints.json").read_text()):
            d = e.get("device", "")
            if d.startswith("tcp:"):
                return d.split(":")[1]
    except Exception:
        pass
    return None


def _pi_poll():
    while True:
        host = _pi_host()
        try:
            if not host:
                raise OSError("no Pi address")
            d = json.loads(urllib.request.urlopen(f"http://{host}:8766/", timeout=1.5).read())
            d["ok"] = time.time() - d.get("t", 0) < 5
            PI.clear(); PI.update(d)
        except Exception:
            PI.clear(); PI["ok"] = False
        time.sleep(2.0)


threading.Thread(target=_pi_poll, daemon=True).start()


def _pi_fetch(path: str, timeout: float = 2.0):
    host = _pi_host()
    if not host:
        raise HTTPException(503, "no Pi address")
    try:
        return urllib.request.urlopen(f"http://{host}:8767{path}", timeout=timeout).read()
    except Exception:
        raise HTTPException(503, "sensor view is not running on the Pi (sudo systemctl start x500-sensorview)")


# ---- RTK: serial base receiver -> Pi relay (RTK/pi_relay.py), or NTRIP caster -> this GCS's MAVLink link. Either way the Pixhawk gets GPS_RTCM_DATA.
from . import rtk as rtkmod
RTK_CFG = ROOT / "profile" / "rtk.json"              # what to resume at start-up; removed by Stop. Never holds a password.
NTRIP_CFG = ROOT / "profile" / ".rtk-ntrip.json"     # caster details and password, owner-only; kept across Stop so the form stays filled in
rtk = rtkmod.Feeder(_pi_host, link)


def _ntrip_saved() -> dict:
    try:
        return json.loads(NTRIP_CFG.read_text())
    except (OSError, ValueError):
        return {}


def _ntrip_save(c: dict) -> None:
    fd = os.open(NTRIP_CFG, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
    os.fchmod(fd, 0o600)
    with os.fdopen(fd, "w") as f:
        json.dump(c, f)


def _ntrip_start(c: dict) -> None:
    rtk.start_ntrip(c["host"], int(c["port"]), c["mount"], c["user"], c["password"], bool(c.get("tls", True)))


@app.on_event("startup")
def _rtk_resume() -> None:
    try:
        c = json.loads(RTK_CFG.read_text())
        if c.get("source") == "ntrip":
            _ntrip_start(_ntrip_saved())
        elif any(p["device"] == c["device"] for p in rtkmod.list_base_ports()):    # only if the base receiver is plugged in again
            rtk.start(c["device"], int(c.get("baud", 115200)), c.get("host"))
    except Exception:
        pass


@app.get("/api/rtk")
def rtk_status():
    c = _ntrip_saved()
    ntrip = {k: c.get(k) for k in ("host", "port", "mount", "user", "tls")} | {"has_password": bool(c.get("password"))}     # this endpoint is readable from the network: no password
    return {"status": rtk.status(), "ports": rtkmod.list_base_ports(), "ntrip": ntrip}


@app.post("/api/rtk/start")
def rtk_start(body: dict = Body(...)):
    if body.get("source") == "ntrip":
        saved = _ntrip_saved()
        host, mount, user = (str(body.get(k) or saved.get(k) or "").strip() for k in ("host", "mount", "user"))
        password = str(body.get("password") or saved.get("password") or "")
        if not (host and mount and user and password):
            raise HTTPException(400, "fill in the caster address, mountpoint, username and password")
        try:
            port = int(body.get("port") or saved.get("port") or 2101)
        except (TypeError, ValueError):
            raise HTTPException(400, "the caster port must be a number")
        c = {"host": host, "port": port, "mount": mount.lstrip("/"), "user": user, "password": password, "tls": bool(body.get("tls", saved.get("tls", True)))}
        _ntrip_save(c)
        _ntrip_start(c)
        RTK_CFG.write_text(json.dumps({"source": "ntrip"}))
        return rtk.status()
    dev = str(body.get("device", "")).strip()
    if not dev:
        raise HTTPException(400, "pick the base station's serial port")
    baud = int(body.get("baud", 115200)); host = (body.get("host") or "").strip() or None
    rtk.start(dev, baud, host)
    RTK_CFG.write_text(json.dumps({"source": "serial", "device": dev, "baud": baud, "host": host}))
    return rtk.status()


@app.post("/api/rtk/stop")
def rtk_stop():
    rtk.stop()
    RTK_CFG.unlink(missing_ok=True)
    return rtk.status()


@app.get("/api/pi/sensors")
def pi_sensors():
    """Camera/lidar state from the Pi's sensor view (read-only proxy, so phones and the dashboard never talk to the Pi directly)."""
    return JSONResponse(json.loads(_pi_fetch("/state.json")))


@app.get("/api/pi/cam.jpg")
def pi_cam():
    from fastapi.responses import Response
    return Response(_pi_fetch("/cam.jpg"), media_type="image/jpeg", headers={"Cache-Control": "no-store"})


@app.get("/api/snapshot")
def snapshot():
    return {**link.snapshot(), "pi": dict(PI)}


@app.websocket("/ws")
async def ws(sock: WebSocket):
    if (sock.client.host if sock.client else "") not in LOCAL_HOSTS and not _lan_key_ok(sock.cookies, sock.query_params):
        await sock.close(code=4401)
        return
    await sock.accept()
    seq = link.ev_seq
    sseq = link.sample_seq
    try:
        while True:
            evs = [e for e in list(link.events) if e["seq"] > seq]
            if evs:
                seq = evs[-1]["seq"]
            sm = [x for x in list(link.samples) if x["s"] > sseq] if link.tune_active else []
            if sm:
                sseq = sm[-1]["s"]
            await sock.send_text(json.dumps({"snap": {**link.snapshot(), "pi": dict(PI)}, "events": evs, "samples": sm}, default=str))
            await asyncio.sleep(0.066)
    except (WebSocketDisconnect, RuntimeError):
        return


@app.get("/api/link/stats")
def link_stats():
    now = time.time()
    return {"messages": [{"type": t, "count": n, "age": round(now - link.msg_t.get(t, now), 2)} for t, n in sorted(link.msg_n.items())],
            "params": len(link.params), "sysid": link.sysid, "device": link.device, "stream_retries": getattr(link, "stream_acks", {})}


@app.get("/api/messages")
def messages(n: int = 100):
    return list(link.status_log)[-n:]


# ---------------------------------------------------------------- parameters
@app.post("/api/params/fetch")
def params_fetch():
    need_link()
    return {"count": link.fetch_params(), "expected": link.param_count, "missing": link.param_missing[:50]}


@app.get("/api/params")
def params_get():
    m = meta()
    return {"count": len(link.params), "expected": link.param_count,
            "params": [{"name": k, "value": v["value"], "type": v["type"], **({"meta": m[k]} if k in m else {})}
                       for k, v in sorted(link.params.items())]}


@app.post("/api/params/set")
def params_set(body: dict = Body(...)):
    need_link()
    old = link.params.get(body["name"], {}).get("value")
    ok, now = link.set_param(body["name"], float(body["value"]))
    with prof.CHANGELOG.open("a") as f:
        f.write(json.dumps({"t": time.time(), "stage": body.get("why", "manual"), "name": body["name"], "old": old, "want": float(body["value"]), "got": now, "ok": ok}) + "\n")
    if not ok:
        raise HTTPException(502, f"autopilot did not confirm {body['name']} (now {now})")
    return {"ok": True, "value": now}


@app.post("/api/params/diff")
def params_diff(body: dict = Body(...)):
    want = prof.parse_param_text(body["text"])
    rows = []
    for k, v in want.items():
        cur = link.params.get(k, {}).get("value")
        rows.append({"name": k, "file": v, "current": cur, "same": cur is not None and abs(cur - v) < 1e-5 * max(1, abs(v)),
                     "exists": k in link.params})
    return rows


@app.post("/api/params/apply")
def params_apply(body: dict = Body(...)):
    need_link()
    res = []
    for k, v in body["values"].items():
        ok, now = link.set_param(k, float(v))
        res.append({"name": k, "ok": ok, "value": now})
    return res


@app.get("/api/params/export", response_class=PlainTextResponse)
def params_export():
    return "".join(f"{k},{v['value']:.9g}\n" for k, v in sorted(link.params.items()))


@app.post("/api/params/backup")
def params_backup(label: str = ""):
    need_link()
    return {"name": prof.save_backup(link, label)}


@app.get("/api/params/backups")
def params_backups():
    return prof.list_backups()


@app.get("/api/params/backups/{name}", response_class=PlainTextResponse)
def params_backup_get(name: str):
    p = prof.BACKUP_DIR / Path(name).name
    if not p.exists():
        raise HTTPException(404)
    return p.read_text()


# ---------------------------------------------------------------- profile
@app.get("/api/profile")
def profile_get():
    return prof.plan(link)


@app.post("/api/profile/apply")
def profile_apply(body: dict = Body(...)):
    need_link()
    if link.snapshot().get("vehicle", {}).get("armed"):
        raise HTTPException(409, "disarm first")
    if not link.params:
        link.fetch_params()
    backup = prof.save_backup(link, f"before-profile-{body['stage']}")
    res = prof.apply_stage(link, body["stage"])
    res["backup"] = backup
    return res


# ---------------------------------------------------------------- commands
@app.post("/api/cmd/arm")
def cmd_arm(body: dict = Body(...)):
    need_link()
    if body.get("confirm") != "ARM":
        raise HTTPException(400, "type ARM to confirm")
    return {"result": link.arm(True)}


@app.post("/api/cmd/disarm")
def cmd_disarm():
    need_link()
    return {"result": link.arm(False)}


@app.post("/api/cmd/kill")
def cmd_kill():
    need_link()
    return {"result": link.kill()}


# ---- position nudges on RTK (GUIDED position targets, fence/height/step limits in gcs/nudge.py)
from .nudge import Nudger, NudgeError
nudger = Nudger(link)


def _nudge(fn, *a, **kw):
    need_link()
    try:
        return fn(*a, **kw)
    except NudgeError as e:
        raise HTTPException(409, str(e))


@app.get("/api/nudge")
def nudge_state():
    return nudger.state()


@app.post("/api/nudge/hold")
def nudge_hold(body: dict = Body(default={})):
    return _nudge(nudger.hold, allow_gps=bool(body.get("allow_gps", False)))


@app.post("/api/nudge/move")
def nudge_move(body: dict = Body(...)):
    try:
        r, f, u = (float(body.get(k, 0) or 0) for k in ("right", "forward", "up"))
    except (TypeError, ValueError):
        raise HTTPException(400, "right/forward/up must be numbers (metres)")
    if sum(1 for v in (r, f, u) if v) != 1:
        raise HTTPException(400, "move one axis at a time")
    return _nudge(nudger.move, right=r, forward=f, up=u)


@app.post("/api/nudge/home")
def nudge_home():
    return _nudge(nudger.home)


@app.post("/api/nudge/release")
def nudge_release():
    return _nudge(nudger.release)


@app.post("/api/cmd/mode")
def cmd_mode(body: dict = Body(...)):
    need_link()
    if body["mode"] not in MODE_BY_NAME:
        raise HTTPException(400, "unknown mode")
    return {"ok": link.set_mode(body["mode"])}


# ---- ELRS receiver power switch: an autopilot RELAY wired to a switch on the receiver's 5 V (see README: "Radio / ELRS power switch")
def _elrs_switch():
    func, pin = link.read_param("RELAY1_FUNCTION"), link.read_param("RELAY1_PIN")
    return {"configured": bool(func == 1 and pin is not None and pin >= 0), "pin": pin, "function": func}


@app.get("/api/elrs_power")
def elrs_power_status():
    need_link()
    st = _elrs_switch(); st["armed"] = bool((link.snapshot().get("vehicle") or {}).get("armed"))
    return st


@app.post("/api/cmd/elrs_power")
def cmd_elrs_power(body: dict = Body(...)):
    """action: off | on | reset (off 2 s, then on). Refused while armed: the radio link would drop and the drone would failsafe."""
    need_link()
    action = body.get("action")
    if action not in ("off", "on", "reset"):
        raise HTTPException(400, "action must be off, on or reset")
    if (link.snapshot().get("vehicle") or {}).get("armed"):
        raise HTTPException(409, "the drone is ARMED: not switching the radio receiver off")
    if not _elrs_switch()["configured"]:
        raise HTTPException(409, "no power switch wired for the receiver: set RELAY1_FUNCTION=1 and RELAY1_PIN (the AUX pin that drives the switch)")
    RELAY = 181                                           # MAV_CMD_DO_SET_RELAY: p1 = relay number (0 = RELAY1), p2 = 1 on / 0 off
    if action in ("off", "reset"):
        link.send_command(RELAY, 0, 0)
    if action == "reset":
        time.sleep(2.0)
    if action in ("on", "reset"):
        link.send_command(RELAY, 0, 1)
    return {"ok": True, "action": action}


# ---- soft safety switch: the GCS equivalent of pressing the hardware button (MAV_CMD_DO_SET_SAFETY_SWITCH_STATE). Disarmed only.
@app.post("/api/cmd/safety")
def cmd_safety(body: dict = Body(...)):
    """state: "off"  = safety OFF (motor outputs live, ESCs stop beeping, arming allowed) | "on" = safety ON (outputs blocked).
    Needs confirm="SAFETY". Refused while armed."""
    need_link()
    if body.get("confirm") != "SAFETY":
        raise HTTPException(400, "confirm with SAFETY")
    if body.get("state") not in ("off", "on"):
        raise HTTPException(400, "state must be off or on")
    if (link.snapshot().get("vehicle") or {}).get("armed"):
        raise HTTPException(409, "the drone is ARMED: not changing the safety switch")
    SWITCH = 5300                                          # MAV_CMD_DO_SET_SAFETY_SWITCH_STATE: p1 = 1 DANGEROUS (safety OFF), 0 SAFE (safety ON)
    res = link.send_command(SWITCH, 1 if body["state"] == "off" else 0)
    if res not in (0, None):
        raise HTTPException(409, f"the autopilot refused the safety command (result {res}); the hardware button or BRD_SAFETY_DEFLT=0 are the alternatives")
    return {"result": res, "state": body["state"]}


@app.post("/api/cmd/reboot")
def cmd_reboot():
    need_link()
    link.reboot()
    return {"ok": True}


# Flight-controller buzzer songs (MML, ArduPilot ToneAlarm dialect). Audio only - never touches motors or params.
TUNES = {
    "ode": "MFT150L8O4EEFGGFEDCCDEL6E.L16DL4D",
    "twinkle": "MFT140L4O4CCGGL4AAL2GL4FFEEDDL2C",
    "siren": "MFT255L16O4CDEFGABO5CBAGFEDCO4",
    "beep": "MFT200L16O6CEGO7C",
}


@app.post("/api/cmd/tune")
def cmd_tune(body: dict = Body(...)):
    """Play a song on the Pixhawk buzzer (MAVLink PLAY_TUNE). Refused while armed."""
    need_link()
    if link.snapshot().get("vehicle", {}).get("armed"):
        raise HTTPException(409, "disarm first")
    name = body.get("song")
    if name not in TUNES:
        raise HTTPException(400, f"unknown song, pick one of {', '.join(TUNES)}")
    t = TUNES[name].encode()
    # the link's own dialect is MAVLink v1 (no PLAY_TUNE, id 258), so pack this one message as v2 on the same port
    from pymavlink.dialects.v20 import ardupilotmega as apm
    with link.lock:
        apm.MAVLink(link.m, srcSystem=255, srcComponent=190).play_tune_send(link.sysid, link.compid, t[:30], t[30:230])
    return {"ok": True, "song": name}


@app.get("/api/tunes")
def tunes_list():
    return list(TUNES)


@app.get("/api/msg/{mtype}")
def last_msg(mtype: str):
    """Last received MAVLink message of one type, as a dict (for debugging sensors)."""
    need_link()
    m = link.msgs.get(mtype.upper())
    if m is None:
        raise HTTPException(404, "not received yet")
    return {"age": time.time() - link.msg_t.get(mtype.upper(), 0), **m.to_dict()}


@app.get("/api/logs")
def logs_list():
    need_link()
    return link.log_list()


_dl: dict = {}


@app.post("/api/logs/download")
def logs_download(body: dict = Body(...)):
    """Start a background download of one dataflash log to profile/logs/. Poll GET /api/logs/download."""
    need_link()
    if _dl.get("running"):
        raise HTTPException(409, "a download is already running")
    lid, size = int(body["id"]), int(body["size"])
    dest = prof.CHANGELOG.parent / "logs"; dest.mkdir(exist_ok=True)
    path = dest / f"log{lid:03d}.BIN"
    _dl.clear(); _dl.update(running=True, id=lid, size=size, done=0, path=str(path))

    def work():
        try:
            link.log_download(lid, size, str(path), _dl)
            _dl.update(ok=True)
        except Exception as e:  # noqa: BLE001
            _dl.update(ok=False, error=str(e))
        finally:
            _dl["running"] = False
    threading.Thread(target=work, daemon=True).start()
    return {"started": True, "path": str(path)}


@app.get("/api/logs/download")
def logs_download_status():
    return _dl


@app.post("/api/cmd/calibrate")
def cmd_calibrate(body: dict = Body(...)):
    need_link()
    what = body["what"]
    if link.snapshot().get("vehicle", {}).get("armed"):
        raise HTTPException(409, "disarm first")
    if what == "accel_confirm":
        link.accel_confirm(body["position"])
        return {"ok": True}
    return {"result": link.calibrate(what)}


@app.post("/api/cmd/mag")
def cmd_mag(body: dict = Body(...)):
    need_link()
    action = body["action"]
    if action == "start": return {"result": link.mag_cal_start(int(body.get("mask", 0)))}
    if action == "accept": return {"result": link.mag_cal_accept(int(body.get("mask", 0)))}
    if action == "cancel": return {"result": link.mag_cal_cancel(int(body.get("mask", 0)))}
    raise HTTPException(400)


@app.post("/api/cmd/motor_test")
def cmd_motor_test(body: dict = Body(...)):
    """Spin one motor by MAIN OUT number. Guarded: disarmed, explicit props-off confirmation, capped throttle/time."""
    need_link()
    snap = link.snapshot()
    if snap.get("vehicle", {}).get("armed"):
        raise HTTPException(409, "disarm first")
    if body.get("props_off") is not True:
        raise HTTPException(400, "props_off confirmation required - the motor test is refused with propellers fitted")
    out = int(body["output"])
    pct = float(body.get("throttle_pct", 10))
    sec = float(body.get("seconds", 3))
    if not 1 <= out <= 4:
        raise HTTPException(400, "output must be 1-4")
    if not 0 < pct <= MAX_TEST_PCT or not 0 < sec <= MAX_TEST_SEC:
        raise HTTPException(400, f"throttle <= {MAX_TEST_PCT}% and time <= {MAX_TEST_SEC}s")
    slot = prof.load_profile()["frame"]["motor_test_slot_for_output"][str(out)]
    res = link.send_command(209, slot, 0, pct, sec, 1, 2)       # DO_MOTOR_TEST, percent throttle
    return {"result": res, "output": out, "slot": slot}


@app.post("/api/cmd/motor_stop")
def cmd_motor_stop():
    need_link()
    link.send_command(209, 1, 0, 0, 0.1, 1, 2, wait=False)
    return {"ok": True}


@app.post("/api/cmd/esc_cal")
def cmd_esc_cal(body: dict = Body(...)):
    """Arm the semi-automatic ESC calibration for the next power-up (ESC_CALIBRATION=3). Props must be off, battery out."""
    need_link()
    if body.get("props_off") is not True:
        raise HTTPException(400, "props_off confirmation required")
    batt = link.snapshot().get("sys", {}).get("voltage", 0) or 0
    if body.get("enable") and batt > 6:
        raise HTTPException(409, f"battery is connected ({batt:.1f} V) - unplug it first, then re-run")
    ok, now = link.set_param("ESC_CALIBRATION", 3 if body.get("enable") else 0)
    return {"ok": ok, "value": now}


# ---------------------------------------------------------------- PID tuning telemetry
@app.post("/api/tune/start")
def tune_start(body: dict = Body(default={})):
    need_link()
    return link.tune_start(int(body.get("mask", 7)), int(body.get("hz", 50)))


@app.post("/api/tune/stop")
def tune_stop():
    if not link.connected:
        link.tune_active = False
        return {"ok": True}
    return link.tune_stop()


# ---------------------------------------------------------------- rig auto-tune (changes gains only; never arms, never moves motors)
tuner = AutoTuner(link)
tuner.on_write = lambda name, old, new, ok: prof.CHANGELOG.open("a").write(json.dumps({"t": time.time(), "stage": "autotune", "name": name, "old": old, "want": new, "got": new if ok else None, "ok": ok}) + "\n")
tuner.on_finish = lambda: prof.save_backup(link, "autotune-final")


@app.post("/api/autotune/start")
def autotune_start(body: dict = Body(default={})):
    need_link()
    if tuner.running:
        return tuner.status()
    axes = [a for a in body.get("axes", ["roll", "pitch"]) if a in ("roll", "pitch", "yaw")]
    if not axes or ("yaw" in axes and len(axes) > 1):
        raise HTTPException(400, "tune roll and pitch together, or yaw on its own")
    if not link.params:
        raise HTTPException(409, "parameters are not loaded yet")
    prof.save_backup(link, "before-autotune")
    try:
        return tuner.start(float(body.get("tilt_max", 15.0)), axes)
    except RuntimeError as e:
        raise HTTPException(409, str(e))


@app.get("/api/autotune/status")
def autotune_status():
    return tuner.status()


@app.post("/api/autotune/stop")
def autotune_stop():
    return tuner.stop("Stopped: best gains kept")


@app.post("/api/autotune/revert")
def autotune_revert():
    need_link()
    if tuner.running:
        tuner.stop("Stopped")
    return tuner.revert_all()


# ---------------------------------------------------------------- geofence
@app.get("/api/fence")
def fence_get():
    need_link()
    try:
        items = link.fence_download()
    except TimeoutError as e:
        raise HTTPException(504, str(e))
    keys = ("FENCE_ENABLE", "FENCE_TYPE", "FENCE_ACTION", "FENCE_ALT_MAX", "FENCE_ALT_MIN", "FENCE_RADIUS", "FENCE_MARGIN", "FENCE_AUTOENABLE")
    return {"polygon": [(i["lat"], i["lon"]) for i in items if i["cmd"] == 5001], "items": items,
            "params": {k: link.params[k]["value"] for k in keys if k in link.params}}


@app.post("/api/fence/polygon")
def fence_polygon(body: dict = Body(...)):
    need_link()
    if link.snapshot().get("vehicle", {}).get("armed"):
        raise HTTPException(409, "disarm first")
    pts = [(float(a), float(b)) for a, b in body.get("points", [])]
    if pts and len(pts) < 3:
        raise HTTPException(400, "a polygon needs at least 3 points (send [] to clear it)")
    try:
        return link.fence_upload(pts)
    except (TimeoutError, ValueError) as e:
        raise HTTPException(504 if isinstance(e, TimeoutError) else 400, str(e))


# ---------------------------------------------------------------- static frontend
@app.get("/api/health")
def health():
    return {"ok": True, "t": time.time(), "connected": link.connected}


if DIST.exists():
    app.mount("/assets", StaticFiles(directory=DIST / "assets"), name="assets")
    app.mount("/models", StaticFiles(directory=DIST / "models"), name="models")

    @app.get("/{path:path}")
    def spa(path: str):
        f = DIST / path
        return FileResponse(f if f.is_file() else DIST / "index.html")
