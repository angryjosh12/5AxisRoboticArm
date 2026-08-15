from ultralytics import YOLO


class ObjectDetector:

    def __init__(self, model_name='yolov8n.pt', conf_threshold=0.6):
        self.model = YOLO(model_name)
        self.conf_threshold = conf_threshold

        # Labels to ignore during pick-and-place detection
        self.ignore_list = ['traffic light', 'person', 'chair', 'tv', 'airplane']

    def detect(self, cv_image):
        results = self.model(cv_image, conf=self.conf_threshold, verbose=False)
        detections = []

        for result in results:
            for box in result.boxes:
                class_id = int(box.cls[0])
                label = self.model.names[class_id]

                # Skip labels present on the ignore list
                if label in self.ignore_list:
                    continue

                x1, y1, x2, y2 = map(int, box.xyxy[0].tolist()[:4])
                confidence = float(box.conf[0])

                detections.append({
                    'bbox': (x1, y1, x2, y2),
                    'label': label,
                    'class_id': class_id,
                    'confidence': confidence,
                })

        return detections