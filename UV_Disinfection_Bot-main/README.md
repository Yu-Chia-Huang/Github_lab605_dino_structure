# UV_Disinfection_Bot
## install yolov8 with conda (make sure that you already install nvidia cuda)
1. install ultralytics
```
conda create -n yolov8 python==3.9
conda activate yolov8
pip install ultralytics

```
2. install pytorch (in the same conda env)
```
conda install pytorch torchvision torchaudio pytorch-cuda=12.1 -c pytorch -c nvidia
```
3. validate your pytorch
```
import torch
print(torch.__version__)
print(torch.cuda.is_available())
```
you'll see "True"

4. rosrun semantic segmentation
```
rosrun semantic_segmentation semantic_segmentation.py
```

## install octotree (c++)
### install dependency
1. opencv -> sudo apt-get install libopencv-dev
2. pcl -> http://pointclouds.org/
3. octoMap -> https://github.com/OctoMap/octomap
4. octoMap tool -> sudo apt install octomap-tools
5. octoVis -> sudo apt install octovis
#### rosrun semantic reconstruction
```
rosrun semantic_reconstruction semantic_reconstruction_node
```
#### map visualize
```
sudo octovis ./map.ot 