// mythread.h
// 线程类 - 负责软件触发模式下的图像采集和目标跟踪

#ifndef MYTHREAD_H
#define MYTHREAD_H

#include <QThread>
#include <QImage>
#include <QMutexLocker>
#include <QRect>
#include <vector>
#include <chrono>
#include <opencv2/opencv.hpp>
#include <opencv2/tracking.hpp>
#include <opencv2/tracking/feature.hpp>
#include <opencv2/core/mat.hpp>
#include <opencv2/core/utility.hpp>
#include <opencv2/highgui.hpp>
#include "cmvcamera.h"
#include "Zhuizong.h"

using namespace cv;

/**
 * @brief 线程类
 * 功能：软件触发模式下的图像采集、目标跟踪和检测
 *
 * 主要特性：
 * - 支持软件触发相机采集
 * - 支持图像旋转和缩放显示
 * - 使用MOSSE算法进行目标跟踪
 * - 固定1个检测框 + 1个追踪框
 * - 基于时间间隔的定时检测
 */
class MyThread : public QThread
{
    Q_OBJECT

public:
    /**
     * @brief 构造函数
     * @param parent 父对象
     */
    explicit MyThread(QObject *parent = nullptr);

    /**
     * @brief 析构函数
     */
    ~MyThread();

    /**
     * @brief 停止相机并关闭窗口
     */
    void stop();

    /**
     * @brief 设置相机对象指针
     * @param camera 相机对象指针
     */
    void getCameraPtr(CMvCamera *camera);

    /**
     * @brief 设置图像对象指针
     * @param image 图像Mat指针
     */
    void getImagePtr(cv::Mat *image);

    /**
     * @brief 开始跟踪（外部调用）
     */
    void startTracking();

    /**
     * @brief 停止跟踪并重置所有状态
     */
    void stopTracking();

    /**
     * @brief 检查硬件触发上升沿
     * @return true 检测到上升沿，false 未检测到
     */
    bool CheckRisingEdge();

    // ========== 公共配置变量 ==========
    QString receivedata = "300";  ///< 检测间隔时间（毫秒）默认300ms

protected:
    /**
     * @brief 线程主运行函数
     * 循环获取图像、更新跟踪、发送检测信号
     */
    void run() override;

signals:
    /**
     * @brief 发送图像用于显示
     * @param image 图像Mat指针
     */
    void signal_messImage(cv::Mat *image);

    /**
     * @brief 发送检测框进行检测
     * @param image 图像Mat指针
     * @param bbox 检测框区域
     */
    void signal_sendForDetection(cv::Mat *image, Rect2d bbox);

    /**
     * @brief 清除标签信号
     */
    void signal_cleanlabel();

public slots:
    /**
     * @brief 接收检测间隔设置
     * @param data 检测间隔时间（毫秒，字符串格式）
     */
    void received(QString data);

    /**
     * @brief 接收图像旋转角度设置
     * @param a 旋转角度 (0:无旋转, 1:顺时针90°, 2:逆时针90°, 3:180°)
     */
    void receiveangle(int a);

private:
    // ========== 相机和图像相关 ==========
    CMvCamera *cameraPtr = nullptr;   ///< 相机对象指针，默认为nullptr
    cv::Mat *imagePtr = nullptr;      ///< 图像Mat指针，默认为nullptr
    QImage *myImage = nullptr;        ///< Qt图像对象指针，默认为nullptr

    // ========== 跟踪相关 ==========
    bool tracking = false;          ///< 是否正在跟踪，默认false
    Zhuizong *zhuizong = nullptr;   ///< 跟踪辅助工具对象，默认为nullptr
    cv::Ptr<cv::MultiTracker> multiTracker;  ///< OpenCV多目标跟踪器
    std::vector<cv::Scalar> colors;          ///< 框的颜色列表

    // ========== 配置参数 ==========
    int angle1 = 0;       ///< 图像旋转角度 (0/1/2/3)，默认0不旋转

    // ========== 时间相关 ==========
    std::chrono::steady_clock::time_point lastDetectionTime;  ///< 上次检测时间点
};

#endif // MYTHREAD_H
