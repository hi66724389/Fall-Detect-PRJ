#line 1 "D:\\code\\temp\\human_detection_resources.md"
# Human Detection and Fall-Related Data Resources

This list focuses on datasets and model sources you can use to improve person detection and fall detection.

## Person Detection (General)

1. COCO 2017 (person class)
- Link: https://cocodataset.org/
- Use: general person detection training and validation.

2. INRIA Person Dataset
- Link: https://pascal.inrialpes.fr/data/human/
- Use: classic pedestrian/person detection benchmark.

3. WiderPerson
- Link: https://github.com/haianhtran/WiderPerson
- Use: crowded and varied person scenes.

4. CrowdHuman
- Link: https://www.crowdhuman.org/
- Use: heavy occlusion and dense crowd person detection.

## Fall Detection (Action / Event)

1. UP-Fall Detection Dataset
- Link: https://sites.google.com/up.edu.mx/har-up/
- Use: wearable sensor + video based fall activity labels.

2. UR Fall Detection Dataset (URFD)
- Link: http://fenix.univ.rzeszow.pl/~mkepski/ds/uf.html
- Use: RGB videos for fall vs non-fall classification.

3. Le2i Fall Detection Dataset
- Link: https://le2i.cnrs.fr/Fall-detection-Dataset?lang=en
- Use: indoor scenes with multiple activities and falls.

4. SisFall Dataset (sensor focused)
- Link: https://github.com/ABNerUCR/SisFall_dataset
- Use: IMU-based fall analysis (good for ESP32-side logic validation).

## Pretrained Model Sources

1. Ultralytics YOLO (YOLOv8/YOLO11)
- Link: https://docs.ultralytics.com/
- Use: strong real-time person detection baseline.

2. OpenCV HOG default people detector
- Link: https://docs.opencv.org/
- Use: no external model files required, CPU friendly baseline.

3. MediaPipe Pose
- Link: https://developers.google.com/mediapipe
- Use: posture keypoints to reduce false alarms for lying/sitting.

## Practical Recommendation

- Keep current HOG pipeline as baseline.
- Upgrade person detection to YOLO person class.
- Add pose-angle checks (e.g., torso inclination + hip/shoulder geometry).
- Use URFD or Le2i clips to tune thresholds for your camera angle.
