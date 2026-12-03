import zipfile, pathlib, shutil

src = pathlib.Path(r"D:\AI stuff\SteamController\.tools\dl\mingit.zip")
dst = pathlib.Path(r"D:\AI stuff\SteamController\.tools\git")

if dst.exists():
    shutil.rmtree(dst)
dst.mkdir(parents=True)

with zipfile.ZipFile(src) as z:
    names = [n for n in z.namelist() if n]
    top = {n.split("/")[0] for n in names}
    single_root = len(top) == 1
    if single_root and any(n.startswith(list(top)[0] + "/") for n in names):
        root = top.pop()
        z.extractall(dst)
        inner = dst / root
        for item in list(inner.iterdir()):
            item.rename(dst / item.name)
        inner.rmdir()
    else:
        # already flat
        z.extractall(dst)
print("extracted:", sorted(p.name for p in dst.iterdir()))
