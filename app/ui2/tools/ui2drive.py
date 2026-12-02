r"""ui2drive.py: operate the 6DOF Rig app as a user would, from outside, through its test-only automation channel.
You see the app only through screenshots. Coordinates are pixels inside the app window (0,0 = top-left of the window's content).

  python ui2drive.py size                         the window's width and height
  python ui2drive.py screenshot <file.png>        a picture of the app window (open it to look)
  python ui2drive.py click <x> <y>                left click   (add "right" for a right click, "double" for a double click)
  python ui2drive.py move <x> <y>                 move the mouse (hover)
  python ui2drive.py drag <x1> <y1> <x2> <y2>     press at x1,y1, move to x2,y2, release (sliders)
  python ui2drive.py scroll <x> <y> <clicks>      mouse wheel at x,y (negative = down, positive = up)
  python ui2drive.py type "<text>"                type text into the field that has the cursor
  python ui2drive.py key <name>                   enter tab backspace escape delete left right up down home end pageup pagedown space ctrl+a
  python ui2drive.py wait <ms>                    wait (things on the rig take time)
"""
import json, os, socket, sys, time

STATE = os.environ.get("STEWART_UI2_STATE") or os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "run", "current.json")


def send(obj):
    with open(STATE) as f: port = json.load(f)["auto_port"]
    s = socket.create_connection(("127.0.0.1", port), timeout=60)
    try:
        s.sendall((json.dumps(obj) + "\n").encode()); buf = b""
        while b"\n" not in buf:
            d = s.recv(65536)
            if not d: raise ConnectionError("the app closed the connection")
            buf += d
        return json.loads(buf.split(b"\n", 1)[0])
    finally: s.close()


def main():
    a = sys.argv[1:]
    if not a: print(__doc__); return 2
    c = a[0]
    try:
        if c == "wait": time.sleep(float(a[1]) / 1000.0); r = {"ok": True}
        elif c == "size": r = send({"cmd": "size"})
        elif c == "screenshot": r = send({"cmd": "screenshot", "path": os.path.abspath(a[1])}); r["file"] = os.path.abspath(a[1])
        elif c == "click":
            o = {"cmd": "click", "x": float(a[1]), "y": float(a[2])}
            if "right" in a[3:]: o["button"] = "right"
            if "double" in a[3:]: o["count"] = 2
            r = send(o)
        elif c == "move": r = send({"cmd": "move", "x": float(a[1]), "y": float(a[2])})
        elif c == "drag": r = send({"cmd": "drag", "x1": float(a[1]), "y1": float(a[2]), "x2": float(a[3]), "y2": float(a[4])})
        elif c == "scroll": r = send({"cmd": "scroll", "x": float(a[1]), "y": float(a[2]), "dy": float(a[3])})
        elif c == "type": r = send({"cmd": "type", "text": a[1]})
        elif c == "key": r = send({"cmd": "key", "name": a[1]})
        else: print(__doc__); return 2
    except (OSError, IndexError, ValueError) as e:
        print(json.dumps({"ok": False, "error": "%s (is the app running?)" % e})); return 1
    print(json.dumps(r))
    return 0 if r.get("ok") else 1


if __name__ == "__main__":
    sys.exit(main())
