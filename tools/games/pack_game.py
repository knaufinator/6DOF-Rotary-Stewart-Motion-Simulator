r"""pack_game.py: make a game plugin package (.simgame) from a folder (docs/GAME_PLUGIN_FORMAT.md, docs/ADDING_A_GAME.md).

  python pack_game.py <folder> [--dll <plugin.dll>] --out <name>.simgame
  python pack_game.py --show <name>.simgame

<folder> holds game.json and every other file the game needs (profile.json, session.json, ...). The plugin DLL is either in the
folder already (named as game.json's plugin.file) or given with --dll (it goes into the package under plugin.file; when game.json
names no file, the DLL's own file name). The packer fills in plugin.sha256, checks the manifest's basic rules and writes a plain
zip with every entry STORED (no compression) and a fixed timestamp, so the same input always gives the same package (and the
engine's cache folder stays the same). Exit 0 ok, 1 error (the reason on stderr). Python 3, standard library only.
"""
import argparse, hashlib, json, os, re, sys, zipfile

FORMAT, VERSION = "stewart-game", 1
NAME_RE = re.compile(r"^[A-Za-z0-9._-]+(/[A-Za-z0-9._-]+)*$")


def fail(msg):
    print("pack_game: " + msg, file=sys.stderr)
    sys.exit(1)


def pack(folder, dll, out):
    mpath = os.path.join(folder, "game.json")
    try:
        with open(mpath, encoding="utf-8") as f: m = json.load(f)
    except (OSError, ValueError) as ex: fail("%s: %s" % (mpath, ex))
    if m.get("format") != FORMAT or m.get("version") != VERSION: fail("game.json: format must be %r and version %d" % (FORMAT, VERSION))
    key = m.get("key", "")
    if not re.match(r"^[a-z0-9_]{1,48}$", key): fail("game.json: key must be 1..48 of a-z 0-9 _")
    kind = m.get("kind", "game")
    if kind not in ("game", "input"): fail("game.json: kind is game or input")
    if kind == "game" and not (isinstance(m.get("game_id"), int) and 1 <= m["game_id"] <= 65535): fail("game.json: game_id 1..65535")
    plug = m.setdefault("plugin", {})
    files = {}
    for root, _dirs, names in os.walk(folder):
        for n in names:
            full = os.path.join(root, n)
            rel = os.path.relpath(full, folder).replace("\\", "/")
            if rel == "game.json": continue
            if not NAME_RE.match(rel): fail("file name not allowed in a package: %s (letters, digits . _ - only)" % rel)
            with open(full, "rb") as f: files[rel] = f.read()
    if dll:
        name = plug.get("file") or os.path.basename(dll)
        plug["file"] = name
        with open(dll, "rb") as f: files[name] = f.read()
    name = plug.get("file", "")
    if name:
        if "/" in name or not name.lower().endswith(".dll"): fail("game.json: plugin.file is a DLL file name (no folders)")
        if name not in files: fail("the plugin %s is neither in %s nor given with --dll" % (name, folder))
        plug["sha256"] = hashlib.sha256(files[name]).hexdigest()
    elif not plug.get("name"): fail("game.json: plugin needs a file (or the name of an installed plugin)")
    for k in ("default_profile", "session"):
        if m.get(k) and m[k] not in files: fail("game.json names %s=%s, which is not in the folder" % (k, m[k]))
    files["game.json"] = (json.dumps(m, indent=2) + "\n").encode("utf-8")
    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
    tmp = out + ".tmp"
    with zipfile.ZipFile(tmp, "w", zipfile.ZIP_STORED) as z:
        for rel in sorted(files):
            zi = zipfile.ZipInfo(rel, date_time=(1980, 1, 1, 0, 0, 0))
            zi.compress_type = zipfile.ZIP_STORED
            zi.external_attr = 0o644 << 16
            z.writestr(zi, files[rel])
    os.replace(tmp, out)
    print("pack_game: %s (%s %s, %d files, plugin %s)" % (out, kind, key, len(files), name or plug.get("name")))


def show(path):
    with zipfile.ZipFile(path) as z:
        for i in z.infolist(): print("%-32s %9d  %s" % (i.filename, i.file_size, "stored" if i.compress_type == 0 else "COMPRESSED (not readable by the engine)"))
        print(z.read("game.json").decode("utf-8"))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("folder", nargs="?")
    ap.add_argument("--dll")
    ap.add_argument("--out")
    ap.add_argument("--show")
    a = ap.parse_args()
    if a.show: return show(a.show)
    if not a.folder or not a.out: ap.error("folder and --out are needed (or --show FILE)")
    pack(a.folder, a.dll, a.out)


if __name__ == "__main__":
    main()
