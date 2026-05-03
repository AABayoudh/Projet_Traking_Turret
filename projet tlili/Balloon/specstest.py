import torch
import torchvision
import cv2
import yaml
import matplotlib

print("Torch:", torch.__version__)
print("Torchvision:", torchvision.__version__)
print("CUDA available:", torch.cuda.is_available())

if torch.cuda.is_available():
    print("GPU:", torch.cuda.get_device_name(0))

print("OpenCV:", cv2.__version__)
print("YAML OK")
print("Matplotlib:", matplotlib.__version__)

print("\n✅ Environment looks good")