"""best.pt에서 시작해 Gazebo 영상으로 추가 학습한다. 멈춘 뒤 --resume을 붙이면 이어서 한다."""
import os, shutil, sys
H = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); os.environ['YOLO_CONFIG_DIR'] = H + '/.ultralytics'
from ultralytics import YOLO
R = H + '/train'
if '--resume' in sys.argv: YOLO(R + '/box_sim/weights/last.pt').train(resume=True)
else: YOLO(os.path.expanduser('~/ros2_ws/src/krac_vision/weights/best.pt')).train(
    data=H + '/dataset/data.yaml', imgsz=1024, epochs=30, batch=8, workers=6, patience=10, optimizer='AdamW', lr0=5e-4, lrf=.05, warmup_epochs=1,
    mosaic=.5, close_mosaic=8, flipud=.5, fliplr=.5, scale=.3, hsv_h=.02, hsv_s=.5, hsv_v=.4, erasing=0, project=R, name='box_sim', exist_ok=True, plots=False)
os.makedirs(H + '/weights', exist_ok=True); shutil.copy(R + '/box_sim/weights/best.pt', H + '/weights/box_sim.pt')
