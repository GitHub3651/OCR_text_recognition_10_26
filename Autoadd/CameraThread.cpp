// CameraThread.cpp
// 相机线程类实现 - 负责图像采集、目标跟踪和检测

#include "CameraThread.h"
#include <QMessageBox>

/**
 * @brief CameraThread的构造函数
 * @param parent 父对象，用于管理对象的生命周期
 * @param camera CMvCamera对象指针，用于相机操作
 */
CameraThread::CameraThread(QObject *parent, CMvCamera *camera) :
    QThread(parent),
    m_pcMyCamera(camera),
    m_running(true),
    zhuizong(std::make_unique<Zhuizong>())
{
    multiTracker = MultiTracker::create();
    // receivedata 已在头文件中初始化为 "500"
}

CameraThread::~CameraThread()
{
    m_running = false;
    wait();  // 等待线程结束
}

/**
 * @brief 线程主运行函数
 * 功能说明：
 * 1. 从相机获取图像
 * 2. 根据angle2设置进行图像旋转
 * 3. 支持手动选择1个检测框和1个追踪框
 * 4. 使用MOSSE追踪器跟踪运动目标
 * 5. 根据追踪结果更新检测框位置
 */
void CameraThread::run()
{
    std::unique_ptr<Mat> image = std::make_unique<Mat>();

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

    // 设置相机为非阻塞模式
    m_pcMyCamera->setnonblocking(true);
    qDebug() << "Camera thread started, ready to get images";

    // 主循环：持续获取和处理图像
    while (m_running && !m_stopRequested.load()) {
        if (m_pcMyCamera) {
            // 检查停止请求
            if (m_stopRequested.load()) {
                qDebug() << "Stop requested, breaking loop";
                break;
            }

            // 从相机获取图像
            *image = m_pcMyCamera->timesGetImage();
            qDebug() << "Get image success";

            // 根据angle2设置旋转图像
            if (angle2 == 1) {
                // 顺时针旋转90°
                cv::Mat rotatedImg;
                cv::rotate(*image, rotatedImg, cv::ROTATE_90_CLOCKWISE);
                *image = rotatedImg;
            }
            else if (angle2 == 2) {
                // 逆时针旋转90°
                cv::Mat rotatedImg;
                cv::rotate(*image, rotatedImg, cv::ROTATE_90_COUNTERCLOCKWISE);
                *image = rotatedImg;
            }
            else if (angle2 == 3) {
                // 旋转180°
                cv::Mat rotatedImg;
                cv::rotate(*image, rotatedImg, cv::ROTATE_180);
                *image = rotatedImg;
            }

            qDebug() << "Image rotation completed";

            // ========== 跟踪模式 ==========
            if (tracking) {
                // 更新追踪器
                multiTracker->update(*image);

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

                // 如果图像准备好用于主处理，则发送检测信号
                if (m_pcMyCamera->isImageReadyForMain()) {
                    emit signal_cleanlabel();  // 清除标签
                    qDebug() << "Image ready for detection";

                    // 发送检测框进行检测
                    emit signal_sendForDetection(image.get(), detectionBox);

                    qDebug() << "Tracking and detection success";
                }
            }
            // ========== 框设置模式（显示已设置的框） ==========
            else if (detectionBoxSet || trackingBoxSet) {
                // 绘制已设置的检测框
                if (detectionBoxSet) {
                    rectangle(*image, detectionBox, colors[0], 4, 1);
                }
                // 绘制已设置的追踪框
                if (trackingBoxSet) {
                    rectangle(*image, trackingBox, colors[1], 4, 1);
                }
                qDebug() << "Boxes displayed, waiting for tracking to start";
            }

            qDebug() << "Image ready to display";

            // 显示图像
            cv::imshow("MultiTracker", *image);
            emit signal_messImage(image.get());

            qDebug() << "Image displayed";

            // 处理键盘输入
            char key = (char)cv::waitKey(1);

            // 检查窗口是否被关闭
            if (cv::getWindowProperty("MultiTracker", cv::WND_PROP_AUTOSIZE) < 1) {
                qDebug() << "Window closed, breaking loop";
                break;
            }

            // ESC键：退出程序
            if (key == 27) {
                m_running = false;
                qDebug() << "ESC pressed, exiting";
                break;
            }
            // S键：选择ROI区域
            else if (key == 's' || key == 'S') {
                // 步骤1：设置检测框
                if (!detectionBoxSet) {
                    Rect2d box = selectROI("MultiTracker", *image, true, false);
                    if (box.width > 0 && box.height > 0) {
                        detectionBox = box;
                        initialDetectionBox = box;
                        detectionBoxSet = true;
                        qDebug() << "Detection box set at position:" << box.x << box.y;
                    }
                }
                // 步骤2：设置追踪框
                else if (detectionBoxSet && !trackingBoxSet) {
                    Rect2d box = selectROI("MultiTracker", *image, true, false);
                    if (box.width > 0 && box.height > 0) {
                        trackingBox = box;
                        initialTrackingBox = box;
                        trackingBoxSet = true;

                        // 添加MOSSE追踪器
                        multiTracker->add(cv::TrackerMOSSE::create(), *image, trackingBox);
                        tracking = true;

                        qDebug() << "Tracking box set at position:" << box.x << box.y;
                        qDebug() << "Tracking started automatically";

                        // 延迟切换到阻塞模式
                        m_pcMyCamera->deferswitchtoblockingafternextframe();
                    }
                }
            }
            // 回车键：开始跟踪（备用方式）
            else if (key == '\r' || key == '\n') {
                if (!tracking && detectionBoxSet && trackingBoxSet) {
                    multiTracker->add(cv::TrackerMOSSE::create(), *image, trackingBox);
                    tracking = true;
                    qDebug() << "Tracking started via Enter key";
                }
            }
        }

        // 线程休眠，根据receivedata设置的延时
        bool ok;
        msleep(receivedata.toInt(&ok));
    }

    // 清理资源
    cv::destroyAllWindows();
    qDebug() << "Camera thread finished";
}

/**
 * @brief 检查上升沿（用于硬件触发）
 * @return true 检测到上升沿，false 未检测到
 */
bool CameraThread::CheckRisingEdge()
{
    bool previousState = false;
    bool currentState = false;
    bool inputStatus;

    // 获取Line状态
    int nRet = m_pcMyCamera->GetBoolValue("LineStatus", &inputStatus);
    if (nRet != MV_OK) {
        qDebug() << "Failed to get LineStatus. Error code:" << nRet;
        return false;
    }

    currentState = (inputStatus == true);
    bool risingEdgeDetected = (!previousState && currentState);
    previousState = currentState;

    return risingEdgeDetected;
}

/**
 * @brief 强制停止线程
 * 先尝试正常停止，如果超时则强制终止
 */
void CameraThread::forceStop()
{
    qDebug() << "CameraThread::forceStop() called";
    requestStop();

    // 等待线程结束，最多等待1秒
    if (!wait(1000)) {
        qDebug() << "Thread did not finish in time, terminating...";
        terminate();  // 强制终止
        wait();       // 等待终止完成
    }
}

/**
 * @brief 请求停止线程
 * 设置停止标志并通知相机停止阻塞
 */
void CameraThread::requestStop()
{
    qDebug() << "CameraThread::requestStop() called";
    m_stopRequested.store(true);
    m_running = false;

    // 通知CMvCamera停止阻塞
    if (m_pcMyCamera) {
        m_pcMyCamera->requestStop();
    }
}

/**
 * @brief 停止跟踪
 * 重置所有跟踪相关的变量和对象
 */
void CameraThread::stopTracking()
{
    destroyAllWindows();
    multiTracker = cv::MultiTracker::create();
    tracking = false;
    qDebug() << "Tracking stopped and reset";
}

/**
 * @brief 接收延时设置
 * @param data 延时时间（毫秒）
 */
void CameraThread::received(QString data)
{
    receivedata = data;
    qDebug() << "Received delay setting:" << data << "ms";
}

/**
 * @brief 接收图像旋转角度设置
 * @param a 旋转角度标志 (0:无旋转, 1:顺时针90°, 2:逆时针90°, 3:180°)
 */
void CameraThread::receiveangle1(int a)
{
    angle2 = a;
    qDebug() << "Rotation angle set to:" << a;
}
