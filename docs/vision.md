# 비전 모델

[← README](../README.md)

COCO로 사전 학습된 YOLOX-Nano의 head를 클래스 수에 맞게 바꾸고 전체를 미세조정했습니다.

## 1. 데이터 촬영

로버에 고정한 C270 웹캠으로 촬영해 실제 주행 화면과 높이·각도를 맞췄습니다. 거리, 각도, 조명을 바꿔 **세션 2개, 사진 100장**을 모았습니다.

## 2. 라벨링

[makesense.ai](https://www.makesense.ai)에서 바운딩 박스를 그리고 YOLO 형식으로 내보냈습니다. 클래스는 `chichi` 하나입니다.

<img src="images/dataset-labels.jpg" width="560" alt="바운딩 박스가 표시된 학습 데이터">

## 3. 학습

Google Colab GPU에서 100 epoch, 입력 크기 416으로 학습했습니다. 비슷한 사진이 학습과 검증에 함께 들어가 점수가 부풀지 않도록 세션 단위로 약 80:20 분할했습니다.

- [학습 노트북](https://drive.google.com/file/d/1elO4AecVAhrpVvAs6XQKLOeaoSQUdCwr/view)

| 지표 (검증, 마지막 epoch) | 값 |
|---|:-:|
| AP50 | 1.000 |
| AP75 | 0.939 |
| AP50:95 | 0.742 |

전체 epoch 중 최고 AP50:95는 0.757입니다.

> 같은 인형 하나를 세션 하나로 검증한 결과입니다. 촬영하지 않은 환경이나 실제 사람에 대한 성능을 뜻하지 않습니다.

<img src="images/train-log.png" alt="학습 완료 로그">

## 4. 배포

`best_ckpt.pth` → `qrover_nano.onnx` → Edge Impulse → UNO Q

UNO Q의 Linux에서 Python 앱이 추론하고, 결과를 Bridge로 MCU에 전달합니다. 인식 화면과 거리는 웹 대시보드에서 확인할 수 있습니다.

## 5. 센서 융합

| 조건 | 동작 | 보고 |
|---|---|:-:|
| 인형이 보이고 ≤ 200 mm | 비상 진입 (주행은 계속) | `P1` |
| 비상 상태에서 ≤ 100 mm | 즉시 정지 | `P1` |
| > 250 mm | 비상 해제 | `P0` |
| 비상 해제 후 `G` 수신 | 재출발 | `P0` |

인형에 아주 가까워지면 화면에서 잘려 인식이 끊길 수 있습니다. 그래서 비상에 한 번 들어가면 카메라가 놓쳐도 250 mm보다 멀어질 때까지 유지합니다.
