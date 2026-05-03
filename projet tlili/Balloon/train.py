import torch
import os

# Force GPU
device = 0 if torch.cuda.is_available() else 'cpu'

os.system(f"""
python train.py \
--img 640 \
--batch 16 \
--epochs 50 \
--data "D:\projet tlili\Balloon\data.yaml" \
--weights yolov5s.pt \
--device {device} \
--workers 4 \
--name balloon_model
""")
