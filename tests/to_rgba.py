"""Convert synthetic JPGs to raw RGBA + size files for the Node test runner."""
import glob, json, sys
import cv2
for f in glob.glob(f"{sys.argv[1]}/*.jpg"):
    im = cv2.imread(f)
    open(f[:-4] + ".rgba", "wb").write(cv2.cvtColor(im, cv2.COLOR_BGR2RGBA).tobytes())
    json.dump([im.shape[1], im.shape[0]], open(f[:-4] + ".size.json", "w"))
