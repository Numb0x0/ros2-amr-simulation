# Training the waste classifier

The robot finds small objects by depth, cuts each one out of the camera picture and asks a small network which material it is: **paper, plastic, metal, glass** or **other**. This folder holds everything that made that network. The robot itself only needs the result, [`waste_lite0.onnx`](../src/amr_demo/models), and ONNX Runtime.

![Accuracy on photos and on simulated items](../docs/media/waste_network.png)

| Trained on | 364 real photos | 519 pictures of simulated items |
|---|---|---|
| Photos only | 92.6 % | 61.5 % |
| Simulation only | 55.2 % | 99.2 % |
| **Both (used on the robot)** | **92.9 %** | **98.3 %** |
| Classical features + SVM, both | 81.0 % | 94.0 % |
| Classical features + random forest, both | 79.1 % | 94.8 % |

*Four materials, chance level 25 %. None of the photographed or simulated objects was used in training.*

The rows show the **domain gap**: a network that knows only simulated items is almost useless on photos, and one that knows only photos is poor in the simulator. Trained on both, it is as good in each world as a specialist.

## Data

| | Source | Used for |
|---|---|---|
| Photos | [TrashNet](https://github.com/garythung/trashnet) (Gary Thung and Mindy Yang, MIT licence), 2,527 photos of single objects on a light background, 3 of them removed (see below) | 1,757 training, 382 validation, 385 test |
| Simulated items | [`waste_studio.py`](../src/amr_demo/scripts/waste_studio.py): 15 kinds of items of our own design with random shapes, colours and prints, photographed in Gazebo by a copy of the robot's camera. The label is known because the studio knows which item stands where | 3,598 pictures of 1,200 items for training, 300 for validation, 896 for testing |
| Starting weights | EfficientNet-Lite0 from [timm](https://github.com/huggingface/pytorch-image-models) (Apache-2.0), trained on ImageNet | transfer learning: 2,000 photos are too few to start from nothing |

Simulated items are generated from a number. Items below 1000 are for training and validation, items from 1000 on are only for testing, and the waste lying in the simulated building is made of those.

**Leakage.** TrashNet contains the same bottle or jar from several sides, and some photos twice. In a random split, 24 % of the test photos had a twin in the training set; the network got 97 % of those right and 91 % of the others. [`make_split.py`](make_split.py) puts similar photos into one group and gives whole groups to one side. That lowers the result from 93.8 % to an honest 91.9 % (five groups). It also found three photos of glass bottles that were filed a second time as plastic or metal; they are left out.

## Steps

```bash
pip install -r requirements.txt

# 1. photos: dataset-resized.zip from the TrashNet repository, unpacked in this folder

# 2. simulated pictures (ROS 2 workspace needed, about 4 minutes per set)
S=../src/amr_demo/scripts; mkdir -p sim_pictures
studio() { rm -rf /tmp/items; python3 $S/gen_waste_models.py --studio /tmp/items $3 --first-seed $2
           python3 $S/waste_studio.py /tmp/items sim_pictures/$1.npz --light $4 --views $5; }
for k in 0 1 2 3 4 5 6 7; do studio train_$k $((10 * k)) 10 $k 3; done
studio val 500 5 50 4
studio test_building 1000 10 -1 4        # -1 = the light of the simulated building
studio test_light 1000 10 101 2

# 3. starting weights
python3 -c "import timm, torch; torch.save(timm.create_model('efficientnet_lite0', pretrained=True).state_dict(), 'efficientnet_lite0.pth')"

# 4. split; optional, the split of the robot's network is already here (split.json)
python3 make_split.py dataset-resized efficientnet_lite0.pth split.json

# 5. train, test, write the ONNX file
python3 train.py --out runs/both --photos dataset-resized --sim sim_pictures --weights efficientnet_lite0.pth
python3 evaluate.py runs/both --photos dataset-resized --sim sim_pictures
python3 export.py runs/both ../src/amr_demo/models/waste_lite0.onnx
```

Training takes about 45 minutes on two CPU cores. No GPU is needed.

## How it is trained

| What | How | Why |
|---|---|---|
| Transfer learning | The whole network learns, the new output layer five times faster than the rest | The pretrained layers already know edges, textures and shapes; the new layer starts from random numbers |
| Same background everywhere | The robot cuts the object out with its depth picture and puts it on a plain light background, like the photos | The network cannot learn the floor instead of the object |
| Random resolution | In 70 % of the pictures only 36 to 224 pixels are left before they are enlarged again | From 2 m away an item covers about 30 pixels, from 0.2 m about 150 |
| Random direction, light, colour, blur, noise | New for every picture in every epoch | Domain randomisation: nothing of the light of one room may matter |
| Balance | As many photos as simulated pictures in every epoch; rare classes are drawn more often | Otherwise the larger set and the larger classes win |
| Against overfitting | Label smoothing 0.05, dropout, weight decay, running average of the weights, best epoch chosen on the validation pictures | The test pictures are used once, at the end |

## How sure is sure?

The softmax value of a network is not a probability until it has been checked. `evaluate.py` finds the **temperature** (0.76) with which the values fit the hit rate on the validation set: the mean gap falls from 4.0 to 2.6 percentage points.

The robot acts only above **0.80**. The number is a decision, not a guess: an item in the wrong compartment spoils clean material and is counted as four times as bad as one left on the floor. Acting costs 4 (1 − p) on average and leaving it costs p, so acting is right when p > 0.8.

| At the threshold 0.80 | Answers | Wrong among the answers |
|---|---|---|
| Real photos, one picture | 87 % | 4.2 % |
| Simulated items, one picture | 98 % | 0.7 % |
| Simulated items, two or three views | 96 to 98 % | 0.0 % |

Below the threshold the robot turns its hand and looks from another side, up to three times. The probabilities of the views are averaged and not multiplied: two pictures of the same object repeat part of the same error, so they are not independent witnesses.

**Size matters.** Accuracy on photos: 72.5 % at 16 pixels, 87.4 % at 32, 90.7 % at 80, 93.1 % at 160. That is why the robot does not decide from across the room: it drives up and looks from 20 cm above.

## What it cannot do

- **Glass is the hardest material.** On simulated items 6 of the 9 mistakes were glass read as plastic. On photos glass was read as metal five times and as plastic twice, out of 77.
- **TrashNet is not a floor in India.** Its objects are clean and whole, and were photographed on a white board for a course project at Stanford in 2016. Before the network is trusted on the real robot, it needs a few hundred photos from the robot's own camera, of local packaging, crushed and dirty.
- **Wet waste is not covered.** The four compartments are the materials of the *dry* bin in India's Solid Waste Management Rules 2026.
- Only one object per picture. Heaps have to be separated by the depth finder first.
