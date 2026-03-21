import cv2


cap = cv2.VideoCapture(2)

while True:
    ret, frame = cap.read()
    cv2.imshow('frame', frame)
    print(frame.shape)
    cv2.waitKey(1)