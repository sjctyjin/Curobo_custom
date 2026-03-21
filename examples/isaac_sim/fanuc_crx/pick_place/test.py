import torch
import cv2
from transformers import AutoProcessor, AutoModelForZeroShotObjectDetection
import time

# 1. 檢測是否有 GPU
device = "cuda" if torch.cuda.is_available() else "cpu"
print(f"Using device: {device}")

# 2. 載入模型 (這會在第一次執行時下載約 1GB 的權重)
model_id = "IDEA-Research/grounding-dino-base"
processor = AutoProcessor.from_pretrained(model_id)
model = AutoModelForZeroShotObjectDetection.from_pretrained(model_id).to(device)

# 3. 本地圖片或相機讀取
# frame = cv2.imread("scene.jpg") # 或是使用 cv2.VideoCapture(0).read()
# image_rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)


# 4. 設定你的目標 (紙杯、衛生杯)
# text_queries = "paper cup . cup . eyeglasses . person . hair . orange kumquat . black circle ."

text_queries = "egg . fruit . black circle . "

cap = cv2.VideoCapture(1)


frame_count = 0
start_time = time.time()

while True:
    a = time.time()
    ret, frame = cap.read()


    # 5. 推論與解析
    inputs = processor(images=frame, text=text_queries, return_tensors="pt").to(device)
    with torch.no_grad():
        outputs = model(**inputs)

    target_sizes = torch.tensor([frame.shape[:2]])
    results = processor.post_process_grounded_object_detection(
        outputs, target_sizes=target_sizes, threshold=0.35, text_threshold=0.3
    )

    # 6. 標記並輸出
    result = results[0]
    for box, score, label in zip(result["boxes"], result["scores"], result["labels"]):
        b = box.cpu().int().numpy()
        cv2.rectangle(frame, (b[0], b[1]), (b[2], b[3]), (0, 255, 0), 2)
        cv2.putText(frame, f"{label} {score:.2f}", (b[0], b[1]-10),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)
    print("幀數: ",1 / (time.time() - a))
    cv2.imshow("Local DINO Detection", frame)
    cv2.waitKey(1)