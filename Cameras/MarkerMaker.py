#Creates a Marker
import cv2



dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)

marker = cv2.aruco.generateImageMarker(dictionary,40, 400,)

cv2.imwrite("marker40.png", marker)
marker = cv2.copyMakeBorder(marker, 80, 80, 80, 80, cv2.BORDER_CONSTANT, value=255)

cv2.imshow("marker", marker)
cv2.waitKey(0)