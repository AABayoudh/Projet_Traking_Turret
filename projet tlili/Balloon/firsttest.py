import os

os.system("""
python detect.py \
--weights runs/train/balloon_model/weights/best.pt \
--source 0 \
--img 640 \
--conf 0.4
""")