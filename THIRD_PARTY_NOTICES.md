# Third-party files

These files are included in the repository but are not ours, and the Apache-2.0 licence does not apply to them.

| File | Origin | Licence |
|---|---|---|
| `src/amr_demo/models/yolov8n.onnx` | [Ultralytics YOLOv8n](https://github.com/ultralytics/ultralytics), pretrained on COCO. Exported unmodified to ONNX with Ultralytics 8.4.208 (`yolo export model=yolov8n.pt format=onnx imgsz=640 opset=12`) | [AGPL-3.0](src/amr_demo/models/LICENSE.AGPL-3.0) |
| `src/amr_demo/gz_models/horse/` | "[Breyer Horse Of The Year, 2015](https://fuel.gazebosim.org/1.0/GoogleResearch/models/Breyer_Horse_Of_The_Year_2015)", Google Scanned Objects, © 2020 Google LLC. Changed: mesh scaled ×5, made static, box collision added | [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/) |

`src/amr_demo/models/waste_lite0.onnx` is our own network, trained in this project ([training/README.md](training/README.md)). It started from EfficientNet-Lite0 weights of [timm](https://github.com/huggingface/pytorch-image-models) (Apache-2.0, trained on ImageNet) and learned from the photos of [TrashNet](https://github.com/garythung/trashnet) (MIT, © 2017 Gary Thung) and from pictures of our own simulated items. The photos themselves are not included.

The YOLOv8n weights are used only by the animal detector. AGPL-3.0 has strong sharing conditions, so check it before using this project in a commercial or closed-source product. The rest of the system works without the file.

ROS 2, Nav2, MoveIt 2, Gazebo, OpenCV, ONNX Runtime and MediaPipe are installed separately under their own licences.
