Z1 手眼标定完整步骤

开始操作
从上往下按步骤操作
1.cd mina /z1_controller/build
2.    ./z1_ctrl
3.新开终端输入realsense-viewer
4.移动机械臂
摁2，切换到关节空间
Q/A
W/S
E/D
R/F
T/G
Y/H
分别对应六轴运动到不同位置，但是标定板要在相机范围内
摁9，保存位置，并输入对应标号
摁～，复位
摁0，在输入对应标号，可以切换到那个位置
搞到30个
5.打开mina/z 1_controller/configue
打开其中的savedArmstates.csv找到对应保存的30个位置，复制
6.然后粘贴到z1_controller /config/eyehandpose.csv,直接覆盖
7.启动vscode的capture_img_pose.py
在VSCODE开一个终端，然后cd mina /z1_controller/build
./z1_ctrl
启动机械臂
然后机械臂会自己移动
8.照片会保存到handeye_img_pose/img里面
9然后启动Z1_newcal.py
就会输出最后的路径，去看就可以了