import cv2
import time
import depthai as dai
import numpy as np


#TODO: Measure width and lenght for OAK camera


with dai.Pipeline() as pipeline:
    cam = pipeline.create(dai.node.Camera).build()
    output = cam.requestOutput((640, 480), type=dai.ImgFrame.Type.BGR888p)
    queue = output.createOutputQueue()

    pipeline.start()
    previous = time.time()

    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    detector = cv2.aruco.ArucoDetector(dictionary)

    while pipeline.isRunning():
        packet = queue.get()
        frame = packet.getCvFrame()

        #Detect Marker------------------------------------
        corners, ids, rejected = detector.detectMarkers(frame)

        if len(corners) > 0:
            point_a = corners[0][0][0]
            point_b = corners[0][0][1]
            width = np.linalg.norm(point_a - point_b)
            cv2.putText(frame, f"Width: {width:.0f} px", (20, 150), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)
            distance = 3600 / width
            cv2.putText(frame, f"Distance: {distance:.0f} inches", (20, 130), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)
        #FPS---------------------------
        new = time.time()
        difference = new - previous
        fps = 1 / difference
        previous = new
        cv2.putText(frame, f"FPS: {fps:.1f}", (20, 50), cv2.FONT_HERSHEY_SIMPLEX, 2, (0, 0, 0), 3)
        # -------------------------------------
        # Adding text on video
        cv2.putText(frame, "Dima", (400, 440), cv2.FONT_HERSHEY_SIMPLEX, 2, (0, 0, 0), 3)
        # display windows window
        cv2.imshow("my photo", frame)
        # if q is pressed, leave the loop - stop video
        if cv2.waitKey(1) == ord("q"):
            break

cv2.destroyAllWindows()