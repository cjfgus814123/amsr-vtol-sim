"""라벨을 영상 위에 그려 모아 본다. 사용법: show_labels.py 데이터폴더 train|val 결과.jpg [seed]"""
import cv2, glob, random, sys, numpy as np
d, sp, o = sys.argv[1:4]; random.seed(int(sys.argv[4]) if len(sys.argv) > 4 else 0); T = []
fs = [f for f in sorted(glob.glob(f'{d}/images/{sp}/*.jpg')) if open(f.replace('images', 'labels').replace('.jpg', '.txt')).read()]
for f in random.sample(fs, 20):
    im = cv2.imread(f)
    for l in open(f.replace('images', 'labels').replace('.jpg', '.txt')):
        q = (np.array(l.split()[1:], float).reshape(4, 2) * 1024).astype(int); cv2.polylines(im, [q], True, [(0, 255, 255), (0, 0, 255), (255, 0, 0)][int(l[0])], 2)
    cv2.putText(im, f[-11:-4], (20, 60), 0, 2, (0, 0, 0), 3); T.append(cv2.resize(im, (400, 400)))
cv2.imwrite(o, np.vstack([np.hstack(T[i:i+5]) for i in range(0, 20, 5)]))
