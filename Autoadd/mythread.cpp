#include "mythread.h"
#include <QMessageBox>
#include <chrono>
#include <opencv2/opencv.hpp>
#include <QDebug>

/**
 * @brief MyThread构造函数
 * @param parent 父对象
 */
MyThread::MyThread(QObject *parent)
    : QThread{parent},
      myImage(new QImage()),
      zhuizong(nullptr),
      cameraPtr(nullptr),
      imagePtr(nullptr),
      angle1(0)
{
    multiTracker = MultiTracker::create();
    zhuizong = new Zhuizong;
    // receivedata 已在头文件中初始化为 "300"
}

/**
 * @brief 析构函数 - 清理资源
 */
MyThread::~MyThread()
{
    delete myImage;
    if (cameraPtr != nullptr) {
        delete cameraPtr;
    }
    if (imagePtr != nullptr) {
        delete imagePtr;
    }
    delete zhuizong;
}

/**
 * @brief 停止相机并关闭窗口
 */
void MyThread::stop()
{
    if (cameraPtr) {
        cameraPtr->Close();
        cv::destroyAllWindows();
    }
}

/**
 * @brief 接收图像旋转角度设置
 * @param a 旋转角度标志 (0:无旋转, 1:顺时针90°, 2:逆时针90°, 3:180°)
 */
void MyThread::receiveangle(int a)
{
    angle1 = a;
    qDebug() << "Received rotation angle:" << angle1;
}

/**
 * @brief 获取相机指针
 * @param camera 相机对象指针
 */
void MyThread::getCameraPtr(CMvCamera *camera)
{
    cameraPtr = camera;
}

/**
 * @brief 获取图像指针
 * @param image 图像Mat指针
 */
void MyThread::getImagePtr(cv::Mat *image)
{
    imagePtr = image;
}

/**
 * @brief 线程主运行函数
 * 功能说明：
 * 1. 软件触发相机采集图像
 * 2. 根据angle1设置进行图像旋转
 * 3. 支持手动选择1个检测框和1个追踪框
 * 4. 使用MOSSE追踪器跟踪运动目标
 * 5. 定时发送检测信号（基于时间间隔）
 */
void MyThread::run()
{
    // 检查必要的指针是否已设置
    if (cameraPtr == nullptr || imagePtr == nullptr) {
        qDebug() << "Camera or image pointer is null, cannot start thread";
        return;
    }

    // 只有1个检测框和1个追踪框
    Rect2d detectionBox;         // 检测框
    Rect2d initialDetectionBox;  // 检测框的初始位置
    Rect2d trackingBox;          // 追踪框
    Rect2d initialTrackingBox;   // 追踪框的初始位置

    bool detectionBoxSet = false;  // 检测框是否已设置
    bool trackingBoxSet = false;   // 追踪框是否已设置
    bool tracking = false;         // 是否正在跟踪

    // 生成随机颜色用于绘制框
    vector<Scalar> colors;
    zhuizong->getRandomColors(colors, 2);  // 2种颜色：检测框和追踪框

    qDebug() << "MyThread started";

    // 主循环：持续获取和处理图像
    while (cameraPtr) {
        // 软件触发相机采集
        cameraPtr->CommandExecute("TriggerSoftware");

        // 获取图像
        *imagePtr = cameraPtr->timesGetImage();

        // ========== 图像旋转处理 ==========
        if (angle1 == 1) {
            // 顺时针旋转90°
            cv::Mat rotatedImg;
            cv::rotate(*imagePtr, rotatedImg, cv::ROTATE_90_CLOCKWISE);
            *imagePtr = rotatedImg;
            qDebug() << "Image rotated 90° clockwise";
        }
        else if (angle1 == 2) {
            // 逆时针旋转90°
            cv::Mat rotatedImg;
            cv::rotate(*imagePtr, rotatedImg, cv::ROTATE_90_COUNTERCLOCKWISE);
            *imagePtr = rotatedImg;
            qDebug() << "Image rotated 90° counter-clockwise";
        }
        else if (angle1 == 3) {
            // 旋转180°
            cv::Mat rotatedImg;
            cv::rotate(*imagePtr, rotatedImg, cv::ROTATE_180);
            *imagePtr = rotatedImg;
            qDebug() << "Image rotated 180°";
        }

        // 检查图像是否为空
        if (imagePtr->empty()) {
            qDebug() << "Image is empty, breaking loop";
            break;
        }

        // ========== 跟踪模式 ==========
        if (tracking) {
            // 更新追踪器
            multiTracker->update(*imagePtr);

            // 获取更新后的追踪框位置
            Rect2d updatedTrackingBox = multiTracker->getObjects()[0];

            // 计算追踪框的位置变化（位移）
            Point2d displacement = Point2d(
                updatedTrackingBox.x - initialTrackingBox.x,
                updatedTrackingBox.y - initialTrackingBox.y
            );

            // 根据追踪框的移动更新检测框的位置
            detectionBox.x = initialDetectionBox.x + displacement.x;
            detectionBox.y = initialDetectionBox.y + displacement.y;

            // 定时检测逻辑（基于时间间隔）
            auto now = std::chrono::steady_clock::now();
            bool ok;
            int detectionInterval = receivedata.toInt(&ok);

            // 如果达到检测间隔时间，发送检测信号
            if (std::chrono::duration_cast<std::chrono::milliseconds>(now - lastDetectionTime).count() >= detectionInterval) {
                emit signal_cleanlabel();  // 清除标签

                // 发送检测框进行检测
                emit signal_sendForDetection(imagePtr, detectionBox);

                lastDetectionTime = now;
                qDebug() << "Detection signal sent";
            }
        }
        // ========== 框设置模式（显示已设置的框） ==========
        else if (detectionBoxSet || trackingBoxSet) {
            // 绘制已设置的检测框
            if (detectionBoxSet) {
                rectangle(*imagePtr, detectionBox, colors[0], 4, 1);
            }
            // 绘制已设置的追踪框
            if (trackingBoxSet) {
                rectangle(*imagePtr, trackingBox, colors[1], 4, 1);
            }
        }

        // 显示图像
        cv::imshow("MultiTracker", *imagePtr);
        emit signal_messImage(imagePtr);

        // 处理键盘输入
        char key = (char)waitKey(1);

        // 检查窗口是否被关闭
        if (cv::getWindowProperty("MultiTracker", cv::WND_PROP_AUTOSIZE) < 1) {
            qDebug() << "Window closed, breaking loop";
            break;
        }

        // ESC键：退出程序
        if (key == 27) {
            qDebug() << "ESC pressed, exiting";
            break;
        }
        // S键：选择ROI区域
        else if (key == 's' || key == 'S') {
            // 步骤1：设置检测框
            if (!detectionBoxSet) {
                Rect2d box = selectROI("MultiTracker", *imagePtr, true, false);
                if (box.width > 0 && box.height > 0) {
                    detectionBox = box;
                    initialDetectionBox = box;
                    detectionBoxSet = true;
                    qDebug() << "Detection box set at position:" << box.x << box.y;
                }
            }
            // 步骤2：设置追踪框
            else if (detectionBoxSet && !trackingBoxSet) {
                Rect2d box = selectROI("MultiTracker", *imagePtr, true, false);
                if (box.width > 0 && box.height > 0) {
                    trackingBox = box;
                    initialTrackingBox = box;
                    trackingBoxSet = true;

                    // 添加MOSSE追踪器
                    multiTracker->add(cv::TrackerMOSSE::create(), *imagePtr, trackingBox);
                    tracking = true;

                    qDebug() << "Tracking box set at position:" << box.x << box.y;
                    qDebug() << "Tracking started automatically";
                }
            }
        }
        // 回车键：开始跟踪（备用方式）
        else if (key == '\r' || key == '\n') {
            if (!tracking && detectionBoxSet && trackingBoxSet) {
                multiTracker->add(cv::TrackerMOSSE::create(), *imagePtr, trackingBox);
                tracking = true;
                qDebug() << "Tracking started via Enter key";
            }
        }

        // 线程休眠100ms
        msleep(100);
    }

    // 清理资源
    cv::destroyAllWindows();
    qDebug() << "MyThread finished";
}

/**
 * @brief 开始跟踪（外部调用）
 */
void MyThread::startTracking()
{
    tracking = true;
    qDebug() << "Tracking started externally";
}

/**
 * @brief 检查上升沿（用于硬件触发）
 * @return true 检测到上升沿，false 未检测到
 */
bool MyThread::CheckRisingEdge()
{
    static bool previousState = false;
    bool currentState = false;

    bool inputStatus;
    memset(&inputStatus, 0, sizeof(bool));

    // 获取Line状态
    int nRet = cameraPtr->GetBoolValue("LineStatus", &inputStatus);
    if (nRet != MV_OK) {
        qDebug() << "Failed to get LineStatus. Error code:" << nRet;
        return false;
    }

    currentState = (inputStatus == 1);
    bool risingEdgeDetected = (!previousState && currentState);
    previousState = currentState;

    return risingEdgeDetected;
}

/**
 * @brief 接收检测间隔设置
 * @param data 检测间隔时间（毫秒）
 */
void MyThread::received(QString data)
{
    receivedata = data;
    qDebug() << "Received detection interval:" << data << "ms";
}

/**
 * @brief 停止跟踪
 * 重置所有跟踪相关的变量和对象
 */
void MyThread::stopTracking()
{
    destroyAllWindows();
    multiTracker = cv::MultiTracker::create();
    tracking = false;
    qDebug() << "Tracking stopped and reset";
}
