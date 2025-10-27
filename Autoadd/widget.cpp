/**
 * @file widget.cpp
 * @brief 工业视觉识别系统主窗口实现文件
 * @details 实现图像采集、OCR识别、模板匹配、PLC通信等核心功能
 * @author 优化版本
 * @date 2024
 */

#include "widget.h"
#include "ui_widget.h"
#include "SerialPort.h"
#include "waitting.h"
#include "databasesetting.h"
#include "enlarge.h"
#include "choosebarcodedialog.h"
#include "snap7.h"

// Qt核心组件
#include <QTimer>
#include <QThread>
#include <QFileDialog>
#include <QImageReader>
#include <QLabel>
#include <QPainter>
#include <QLineEdit>
#include <QMetaType>
#include <QStandardItemModel>
#include <QHeaderView>
#include <QDebug>
#include <QFile>
#include <QString>
#include <QPixmap>
#include <QMessageBox>
#include <QDesktopServices>
#include <QDateTime>
#include <QApplication>
#include <QTranslator>
#include <QIcon>
#include <QCamera>
#include <QCameraInfo>
#include <QDesktopWidget>
#include <QSettings>
#include <QSplashScreen>
#include <QTextCodec>
#include <QElapsedTimer>
#include <QDir>

// Qt串口和SQL
#include <QtSerialPort/QtSerialPort>
#include <QtSql/QSqlError>
#include <QtSql/QSqlQuery>
#include <QVariantList>
#include <QtSql/QSqlDatabase>

// 标准库
#include <windows.h>
#include <iostream>
#include <memory>
#include <queue>
#include <utility>

#pragma execution_character_set("utf-8")
using namespace std;

// OpenCV全局变量
cv::Point pt1, pt2;

/**
 * @brief Widget构造函数
 * @param parent 父窗口指针
 * @details 初始化UI、相机、OCR模型、定时器等核心组件
 */
Widget::Widget(QWidget *parent)
    : QWidget(parent),
      ui(new Ui::Widget),
      timer(new QTimer(this)),
      timer1(new QTimer(this)),
      imageIndex(0),
      color(1),
      templatematch(nullptr),
      tracking(true),
      zhuizong(nullptr),
      first(false),
      savefirst(false),
      imageLabel(new ImageLabel(this))
{
    ui->setupUi(this);

    // 替换原有QLabel为自定义ImageLabel，支持绘制选择框
    imageLabel = new ImageLabel(this);
    imageLabel->setGeometry(ui->image_undetected->geometry());
    imageLabel->setParent(ui->image_undetected->parentWidget());
    imageLabel->setStyleSheet(ui->image_undetected->styleSheet());
    imageLabel->setFont(ui->image_undetected->font());
    imageLabel->setAlignment(ui->image_undetected->alignment());
    delete ui->image_undetected;
    ui->image_undetected = imageLabel;

    // 注册Qt元类型，用于跨线程信号传递
    qRegisterMetaType<cv::Mat>("cv::Mat");
    qRegisterMetaType<cv::Mat*>("cv::Mat*");
    qRegisterMetaType<Rect2d>("Rect2d");
    qRegisterMetaType<QString>("QString");

    // 初始化追踪对象（使用智能指针）
    unique_ptr<Zhuizong> zhuizong = make_unique<Zhuizong>();

    // 初始化PLC客户端
    client = new TS7Client;

    // 初始化窗口组件
    initWidget();

    // 加载OCR配置文件
    config = new OCRConfig("config1.txt");
    config->PrintConfigInfo();

    // 初始化检测器（DBNet模型）
    det = new DBDetector(config->det_model_dir, config->use_gpu, config->gpu_id,
                         config->gpu_mem, config->cpu_math_library_num_threads,
                         config->use_mkldnn, config->max_side_len, config->det_db_thresh,
                         config->det_db_box_thresh, config->det_db_unclip_ratio,
                         config->visualize, config->use_tensorrt, config->use_fp16);

    // 初始化分类器（角度分类）
    if (config->use_angle_cls == true) {
        cls = new Classifier(config->cls_model_dir, config->use_gpu, config->gpu_id,
                             config->gpu_mem, config->cpu_math_library_num_threads,
                             config->use_mkldnn, config->cls_thresh,
                             config->use_tensorrt, config->use_fp16);
    }

    // 初始化识别器（CRNN模型）
    rec = new CRNNRecognizer(config->rec_model_dir, config->use_gpu, config->gpu_id,
                             config->gpu_mem, config->cpu_math_library_num_threads,
                             config->use_mkldnn, config->char_list_file,
                             config->use_tensorrt, config->use_fp16);

    // 初始化统计变量
    recognitionCompletedFlag = false;
    isCollecting = false;
    totalImages = 0;
    ngImages = 0;
    allResults = "";

    // 设置文本框自动换行
    ui->dateEdit->setWordWrapMode(QTextOption::WordWrap);

    // 连接定时器信号
    connect(timer, &QTimer::timeout, this, &Widget::rightremove);

    // 设置默认值并加载保存的设置
    setupDefaultValues();
    loadSettings();
}

/**
 * @brief Widget析构函数
 * @details 清理所有资源，关闭相机、停止线程、删除临时文件
 */
Widget::~Widget()
{
    delete ui;
    delete myImage;

    // 关闭相机
    if(m_pcMyCamera)
    {
        m_pcMyCamera->Close();
        delete m_pcMyCamera;
        m_pcMyCamera = NULL;
    }

    // 停止工作线程
    if(myThread->isRunning())
    {
        myThread->requestInterruption();
        myThread->wait();
        delete myThread;
    }

    delete templatematch;

    // 删除临时模板文件
    QString filePath = "muban.png";
    QFile file(filePath);
    if (file.exists()) {
        file.remove();
    }
}

/**
 * @brief 初始化Widget组件
 * @details 创建图像保存文件夹、初始化图像对象、创建工作线程、连接信号槽
 */
void Widget::initWidget()
{
    // 初始化设备打开标志
    m_bOpenDevice = false;

    // 创建图像保存文件夹
    QString imagePath = QDir::currentPath() + "/myImage/";
    QDir dstDir(imagePath);
    if(!dstDir.exists())
    {
        if(!dstDir.mkdir(imagePath))
        {
            qDebug() << "创建Image文件夹失败！";
        }
    }

    // 初始化图像指针
    myImage = new Mat();

    // 创建工作线程
    myThread = new MyThread();

    // 创建模板匹配对象
    templatematch = new TemplateMatch();

    // 连接线程信号槽 - 图像显示
    connect(myThread, SIGNAL(signal_messImage(cv::Mat*)), this, SLOT(slot_displayAndDetect(cv::Mat*)));

    // 连接线程信号槽 - 图像检测（根据检测模式选择不同的处理函数）
    QObject::connect(myThread, &MyThread::signal_sendForDetection, this, [this](cv::Mat* img, Rect2d rect) {
        if (ui->comboBox_4->currentIndex() == 2) {
            this->slot_readAndDetect(img, rect);       // OCR识别模式
        } else if(ui->comboBox_4->currentIndex() == 0) {
            this->slot_readAndDetect3(img, rect);      // 模板匹配模式
        }
        else if(ui->comboBox_4->currentIndex() == 1){
            this->slot_readAndDetect4(img, rect);      // 字库匹配模式
        }
    });

    // 连接其他信号槽
    connect(myThread, SIGNAL(signal_cleanlabel()), this, SLOT(slot_clearResultLabel()));
    connect(this, &Widget::rotate, myThread, &MyThread::receiveangle);
    connect(this, &Widget::sendDataTo, myThread, &MyThread::received);
    connect(this, &Widget::imgshibie, templatematch, &TemplateMatch::receshibie);
    connect(this, &Widget::caijianchicun, templatematch, &TemplateMatch::caijiansize);
    connect(this, &Widget::kernal, templatematch, &TemplateMatch::kernel);
    connect(this, &Widget::ssim, templatematch, &TemplateMatch::ssimvalue);
}

/**
 * @brief QImage转换为cv::Mat
 * @param image 输入的QImage对象
 * @return cv::Mat 转换后的OpenCV Mat对象
 */
cv::Mat QImage2cvMat(QImage image)
{
    cv::Mat mat;
    switch (image.format())
    {
    case QImage::Format_ARGB32:
    case QImage::Format_RGB32:
    case QImage::Format_ARGB32_Premultiplied:
    {
        cv::Mat mat_temp = cv::Mat(image.height(), image.width(), CV_8UC4,
                                   (void*)image.constBits(), image.bytesPerLine());
        cvtColor(mat_temp, mat, cv::COLOR_BGRA2BGR);
        break;
    }
    case QImage::Format_RGB888:
        mat = cv::Mat(image.height(), image.width(), CV_8UC3,
                     (void*)image.constBits(), image.bytesPerLine());
        break;
    case QImage::Format_Indexed8:
        mat = cv::Mat(image.height(), image.width(), CV_8UC1,
                     (void*)image.constBits(), image.bytesPerLine());
        break;
    }
    return mat;
}

/**
 * @brief QString转换为std::string
 * @param qstr 输入的QString
 * @return std::string 转换后的标准字符串
 */
string Widget::qstr2str(const QString qstr)
{
    QByteArray cdata = qstr.toLocal8Bit();
    return std::string(cdata);
}

/**
 * @brief 正确剔除操作（发送信号给PLC）
 * @details 向PLC写入0值，表示产品合格，停止定时器
 */
void Widget::rightremove()
{
    if (!client->Connected()) {
        return;
    }

    uint8_t value = 0;
    byte remove_data[1] = {0};
    remove_data[0] = (unsigned char)(0xFF & value);

    // 写入DB1.1033位置，1个字节
    int tmp2 = client->WriteArea(S7AreaDB, 1, 1033, 1, S7WLByte, remove_data);
    if (tmp2 != 0)
    {
        QMessageBox::warning(this, "error", "设置失败");
    }
    timer->stop();
}

/**
 * @brief 错误剔除操作（发送信号给PLC）
 * @details 向PLC写入49值，表示产品不合格，需要剔除，100ms后恢复
 */
void Widget::wrongremove()
{
    if (!client->Connected()) {
        return;
    }

    uint8_t value = 49;
    byte remove_data[1] = {0};
    remove_data[0] = (unsigned char)(0xFF & value);

    // 写入DB1.1033位置，1个字节
    int tmp2 = client->WriteArea(S7AreaDB, 1, 1033, 1, S7WLByte, remove_data);
    if (tmp2 != 0)
    {
        QMessageBox::warning(this, "error", "设置失败");
    }
    else
    {
        // 100ms后调用rightremove恢复信号
        timer->start(100);
    }
}

/**
 * @brief 保存图像（带选择框裁剪）
 * @param format 图像格式（如jpg、png、bmp）
 * @param savePath 保存路径
 * @details 根据用户绘制的选择框裁剪图像并保存为模板
 */
void Widget::saveImage(QString format, QString savePath)
{
    if(ui->image_undetected->pixmap() == NULL)
    {
        QMessageBox::warning(this, "警告", "保存失败,未采集到图像！");
        return;
    }

    QPixmap pixmap = *(ui->image_undetected->pixmap());
    QImage img = pixmap.toImage();
    Mat* image = QImageToMat(img);

    // 去除格式字符串中的点号
    if (format.startsWith("."))
    {
        format = format.mid(1);
    }

    // 确保目录存在
    QDir dir;
    if (!dir.mkpath(savePath))
    {
        qDebug() << "目录创建失败！";
        QMessageBox::warning(this, "警告", "保存失败，无法创建目录！");
        delete image;
        return;
    }

    // 获取选择框
    QRect selectionRect = imageLabel->getSelectionRect();
    cv::Mat croppedImage;

    if (selectionRect.isNull()) {
        delete image;
        return;
    } else {
        // 将选择框坐标从QLabel坐标转换为图像坐标
        double xRatio = static_cast<double>(image->cols) / imageLabel->width();
        double yRatio = static_cast<double>(image->rows) / imageLabel->height();

        cv::Rect roi(
            static_cast<int>(selectionRect.left() * xRatio),
            static_cast<int>(selectionRect.top() * yRatio),
            static_cast<int>(selectionRect.width() * xRatio),
            static_cast<int>(selectionRect.height() * yRatio)
        );

        // 确保ROI在图像边界内
        roi &= cv::Rect(0, 0, image->cols, image->rows);

        if (roi.width <= 0 || roi.height <= 0) {
            delete image;
            return;
        } else {
            croppedImage = (*image)(roi);
        }
    }

    muban = &croppedImage;
    string savename = "muban.png";

    if (cv::imwrite(savename, croppedImage))
    {
        QMessageBox::information(this, "提示", "模板muban.png保存成功！");
    }
    else
    {
        QMessageBox::warning(this, "警告", "保存失败！");
    }

    delete image;
}

/**
 * @brief 保存当前显示的图像（无裁剪）
 * @param format 图像格式
 * @param savePath 保存路径
 * @details 保存完整的检测图像到指定目录，用于OK/NG样本收集
 */
void Widget::saveImage2(QString format, QString savePath)
{
    if(ui->image_undetected->pixmap() == NULL)
    {
        QMessageBox::warning(this, "警告", "保存失败,未采集到图像！");
        return;
    }

    QPixmap pixmap = *(ui->image_undetected->pixmap());
    QImage img = pixmap.toImage();

    if (format.startsWith("."))
    {
        format = format.mid(1);
    }

    // 确保目录存在
    QDir dir;
    if (!dir.mkpath(savePath))
    {
        qDebug() << "目录创建失败！";
        return;
    }

    // 生成带时间戳的文件名
    QString curDate = QDateTime::currentDateTime().toString("yyyyMMdd-hhmmss.zzz");
    QString saveName = savePath + curDate + "." + format;

    const QPixmap *curImage = ui->image_undetected->pixmap();
    if (!curImage->save(saveName))
    {
        qDebug() << "保存失败！";
    }
}

/**
 * @brief 显示图像槽函数
 * @param image OpenCV Mat图像指针
 * @details 将OpenCV图像转换为QPixmap并显示在UI上
 */
void Widget::slot_displayAndDetect(cv::Mat *image)
{
    if (!image || image->empty()) {
        return;
    }

    // 转换OpenCV Mat到QImage
    QImage img;
    if (image->channels() == 3) {
        img = QImage((const uchar*)image->data, image->cols, image->rows,
                     image->step, QImage::Format_RGB888).rgbSwapped();
    } else if (image->channels() == 1) {
        img = QImage((const uchar*)image->data, image->cols, image->rows,
                     image->step, QImage::Format_Grayscale8);
    }

    // 显示图像
    QPixmap pixmap = QPixmap::fromImage(img);
    ui->image_undetected->setPixmap(pixmap.scaled(ui->image_undetected->size(),
                                    Qt::KeepAspectRatio, Qt::SmoothTransformation));
}

/**
 * @brief OCR识别检测槽函数
 * @param image 输入图像指针
 * @param diffbox 检测区域
 * @details 使用PaddleOCR进行文字识别，支持中英文、数字识别
 */
void Widget::slot_readAndDetect(cv::Mat *image, Rect2d diffbox)
{
    // 检查延迟剔除队列
    if (!removalQueue.empty() && totalImages >= removalQueue.front().second - 1) {
        qDebug() << "wrongindex" << wrongindex;
        wrongremove();
        removalQueue.pop();
    }

    currentImagesSnapshot = totalImages; // 每次循环中记录当前 totalImages 的快照
        auto start = std::chrono::high_resolution_clock::now();
        if (!image || image->empty()) {
            qDebug() << "Error: Invalid input image.";
            return;
        }
        mode=ui->comboBox_4->currentIndex();
        if(mode==1)
            img1=*image;
        cv::Mat croppedImage;
        //vector<QRect> detectedRects;
        QRect detRect(0,0,0,0);
        QRect detRect1(0,0,0,0);
        // 1红色2绿色3蓝色
        imageLabel->setColor(color);
        //imageLabel->clearGreenRects();
        if(judge)
        {
            j=1;
            x++;
            judge=false;
        }
        if((j-1)%x==0)
        {
            imageLabel->clearGreenRects();
            detectedRects.clear();
            string1.clear();
        }
        if(!first)
        {
            double scaleX = static_cast<double>(ui->image_undetected->width()) / image->cols;
            double scaleY = static_cast<double>(ui->image_undetected->height()) / image->rows;
            int offsetX = (ui->image_undetected->width() - scaleX * image->cols) /2;
            int offsetY = (ui->image_undetected->height() - scaleY * image->rows) /2;
            QRect selectionRect1(
                        static_cast<int>(diffbox.x * scaleX + offsetX),
                        static_cast<int>(diffbox.y * scaleY + offsetY),
                        static_cast<int>(diffbox.width * scaleX),
                        static_cast<int>(diffbox.height * scaleY)
                        );
            selectionRect=selectionRect1;
        }
        else
        {
            QRect selectionRect1(
                        static_cast<int>(diffbox.x ),
                        static_cast<int>(diffbox.y),
                        static_cast<int>(diffbox.width ),
                        static_cast<int>(diffbox.height)
                        );
            selectionRect=selectionRect1;
        }
        // 确保有有效的选择区域
        if (selectionRect.isNull()) {
            //        QMessageBox::warning(this, "警告", "没有选择区域！");
            return;

        }
        xRatio = static_cast<double>(image->cols) / imageLabel->width();
        yRatio = static_cast<double>(image->rows) / imageLabel->height();
        roi=cv::Rect(
                    static_cast<int>(selectionRect.left() * xRatio),
                    static_cast<int>(selectionRect.top() * yRatio),
                    static_cast<int>(selectionRect.width() * xRatio),
                    static_cast<int>(selectionRect.height() * yRatio)

                    );
        roi &= cv::Rect(0, 0, image->cols, image->rows);
        if (roi.width <= 0 || roi.height <= 0) {
            QMessageBox::warning(this, "警告", "选择区域无效！");
            return;
        } else {
            // 提取 ROI
            croppedImage = (*image)(roi);
        }
        if (croppedImage.type() != CV_8UC3)
        {
            cv::Mat temp;
            cv::cvtColor(croppedImage, temp, cv::COLOR_GRAY2BGR);
            croppedImage = temp;
        }
        QString target_qstring = setdatetime();
        std::string target_string = target_qstring.toStdString();
        ui->imagenum->setText(QString::number(totalImages));
        std::vector<std::vector<std::vector<int>>> boxes;
        det->Run(croppedImage, boxes);
        vector<std::pair<std::string, cv::Rect>> str_res = rec->RunOCR(boxes, croppedImage, cls);
        string str;
        std::sort(str_res.begin(), str_res.end(), [](const auto& a, const auto& b) {
            return a.second.y < b.second.y; // 按 Y 坐标升序排序（顶部元素在前）
        });

        // 清空之前的结果
        allResults.clear();
        detectedRects.clear();

        // 现在按排序后的顺序处理结果
        for (size_t i = 0; i < str_res.size(); i++) {
            auto& res = str_res[i];

            // 清理文本：移除非字母数字和中文字符
            res.first.erase(std::remove_if(res.first.begin(), res.first.end(), [this](char c) {
                return !isAlnumOrChinese(c);
            }), res.first.end());

            // 添加处理后的文本（只有一行时不加换行符）
            if (i < str_res.size() - 1) {
                allResults += res.first + '\n'; // 不是最后一行，添加换行符
            } else {
                allResults += res.first; // 最后一行，不加换行符
            }

            // 处理检测区域
            detRect1.setX(res.second.x);
            detRect1.setY(res.second.y);
            detRect1.setWidth(res.second.width);
            detRect1.setHeight(res.second.height);

            // 转换为原始图像坐标
            detRect.setX((detRect1.topLeft().x() + roi.x) / xRatio);
            detRect.setY((detRect1.topLeft().y() + roi.y) / yRatio);
            detRect.setWidth(detRect1.width() / xRatio);
            detRect.setHeight(detRect1.height() / yRatio);
            detectedRects.push_back(detRect);
        }

        // 显示 OCR 结果
        ui->resultlabel_2->setText(QString::fromStdString(allResults));
        ui->resultlabel_2->setWordWrap(true);

        // 增大字体
        QFont font = ui->resultlabel_2->font();
        font.setPointSize(16);
        ui->resultlabel_2->setFont(font);

        // 添加检测框
        for (const auto& rect : detectedRects) {
            imageLabel->addSelectionRect(rect, 2);
        }
        imageLabel->update();

    // 判断识别结果
    if(j % x == 0)
    {
        if (allResults.empty())
        {
            // 识别失败：保存NG图像
            if ((ui->comboBox->currentIndex() == 1) || (ui->comboBox->currentIndex() == 3))
            {
                QString saveDir = selectedDir + "/ng/";
                saveImage2("jpg", saveDir);
            }

            ngImages++;
            totalImages++;
            ui->resultlabel->setText(QString("<font size='10' color='red'>错误！</font>"));

            // 剔除逻辑
            if (wrongindex == 0)
            {
                qDebug() << "wrongindex=0, calling wrongremove immediately";
                wrongremove();
            }
            else
            {
                qDebug() << "wrongindex=" << wrongindex << ", adding to queue for delayed removal";
                removalQueue.push(std::make_pair(totalImages, totalImages + wrongindex));
            }
        }
        else
        {
            if(allResults == target_string)
            {
                // 识别成功：保存OK图像
                totalImages++;
                if ((ui->comboBox->currentIndex() == 2) || (ui->comboBox->currentIndex() == 3))
                {
                    QString saveDir = selectedDir + "/ok/";
                    saveImage2("jpg", saveDir);
                }
                ui->resultlabel->setText(QString("<font size='10' color='SpringGreen'>正确！</font><br>"));
                rightremove();
            }
            else
            {
                // 识别内容不匹配：保存NG图像
                if ((ui->comboBox->currentIndex() == 1) || (ui->comboBox->currentIndex() == 3))
                {
                    QString saveDir = selectedDir + "/ng/";
                    saveImage2("jpg", saveDir);
                }

                ngImages++;
                totalImages++;
                ui->resultlabel->setText(QString("<font size='10' color='red'>错误！</font>"));

                if (wrongindex == 0)
                {
                    qDebug() << "wrongindex=0, calling wrongremove immediately";
                    wrongremove();
                }
                else
                {
                    qDebug() << "wrongindex=" << wrongindex << ", adding to queue for delayed removal";
                    removalQueue.push(std::make_pair(totalImages, totalImages + wrongindex));
                }
            }
        }
    }

    // 更新统计信息
    double hegerate = (1 - static_cast<double>(ngImages) / totalImages) * 100;
    QString str1 = QString::number(hegerate, 'f', 1);
    ui->lineBoxIndex_6->setText(str1);
    ui->ngnum->setText(QString("%1").arg(ngImages));
    ui->imagenum->setText(QString("%1").arg(totalImages));

    // 显示检测耗时
    auto end = std::chrono::high_resolution_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start).count();
    ui->speedLabel->setText(QString("检测耗时 %1 毫秒").arg(duration));

    j++;
}

/**
 * @brief 模板匹配检测槽函数
 * @param image 输入图像指针
 * @param diffbox 检测区域
 * @details 使用SSIM算法进行模板相似度匹配
 */
void Widget::slot_readAndDetect3(cv::Mat *image, Rect2d diffbox)
{
    // 检查延迟剔除队列
    if (!removalQueue.empty() && totalImages >= removalQueue.front().second - 1) {
        qDebug() << "wrongindex" << wrongindex;
        wrongremove();
        removalQueue.pop();
    }

    currentImagesSnapshot = totalImages;
    auto start = std::chrono::high_resolution_clock::now();

    if (!image || image->empty()) {
        qDebug() << "Error: Invalid input image.";
        return;
    }


    cv::Mat croppedImage;

    imageLabel->setColor(color);

    if(judge)
    {
        j = 1;
        x++;
        judge = false;
    }

    if((j-1) % x == 0)
    {
        imageLabel->clearGreenRects();
        detectedRects.clear();
        string1.clear();
    }

    // 计算缩放和偏移
    double scaleX = static_cast<double>(ui->image_undetected->width()) / image->cols;
    double scaleY = static_cast<double>(ui->image_undetected->height()) / image->rows;
    int offsetX = (ui->image_undetected->width() - scaleX * image->cols) / 2;
    int offsetY = (ui->image_undetected->height() - scaleY * image->rows) / 2;

    // 构建选择区域
    if(first)
    {
        QRect selectionRect1(
            static_cast<int>(diffbox.x * scaleX + offsetX),
            static_cast<int>(diffbox.y * scaleY + offsetY),
            static_cast<int>(diffbox.width * scaleX),
            static_cast<int>(diffbox.height * scaleY)
        );
        selectionRect = selectionRect1;
    }
    else
    {
        QRect selectionRect1(
            static_cast<int>(diffbox.x),
            static_cast<int>(diffbox.y),
            static_cast<int>(diffbox.width),
            static_cast<int>(diffbox.height)
        );
        selectionRect = selectionRect1;
    }

    if (selectionRect.isNull()) {
        QMessageBox::warning(this, "警告", "没有选择区域！");
        return;
    }

    xRatio = static_cast<double>(image->cols) / imageLabel->width();
    yRatio = static_cast<double>(image->rows) / imageLabel->height();

    roi = cv::Rect(
        static_cast<int>(selectionRect.left() * xRatio),
        static_cast<int>(selectionRect.top() * yRatio),
        static_cast<int>(selectionRect.width() * xRatio),
        static_cast<int>(selectionRect.height() * yRatio)
    );

    roi &= cv::Rect(0, 0, image->cols, image->rows);

    if (roi.width <= 0 || roi.height <= 0) {
        QMessageBox::warning(this, "警告", "选择区域无效！");
        return;
    }

    croppedImage = (*image)(roi);

    if (croppedImage.type() != CV_8UC3)
    {
        cv::Mat temp;
        cv::cvtColor(croppedImage, temp, cv::COLOR_GRAY2BGR);
        croppedImage = temp;
    }

    emit imgshibie(&croppedImage);

    ui->imagenum->setText(QString::number(totalImages));

    // 执行模板匹配
    QString text = ui->lineEdit_yuzhi->text();
    int number = text.toDouble();
    int ssimvalue = 100 * templatematch->run1(digitTemplates);
    ui->lineBoxIndex->setText(QString::number(ssimvalue));

    // 判断是否达到用户阈值
    QString judge = (ssimvalue > number ? "yes" : "no");

    for (const auto& rect : detectedRects) {
        imageLabel->addSelectionRect(rect, 2);
    }
    imageLabel->update();

    if(j % x == 0)
    {
        if(judge == "no")
        {
            if ((ui->comboBox->currentIndex() == 1) || (ui->comboBox->currentIndex() == 3))
            {
                QString saveDir = selectedDir + "/ng/";
                saveImage2("jpg", saveDir);
            }

            ngImages++;
            totalImages++;
            ui->resultlabel->setText(QString("<font size='10' color='red'>错误！</font>"));

            if (wrongindex == 0)
            {
                qDebug() << "wrongindex=0, calling wrongremove immediately";
                wrongremove();
            }
            else
            {
                qDebug() << "wrongindex=" << wrongindex << ", adding to queue for delayed removal";
                removalQueue.push(std::make_pair(totalImages, totalImages + wrongindex));
            }
        }
        else
        {
            totalImages++;
            if ((ui->comboBox->currentIndex() == 2) || (ui->comboBox->currentIndex() == 3))
            {
                QString saveDir = selectedDir + "/ok/";
                saveImage2("jpg", saveDir);
            }
            ui->resultlabel->setText(QString("<font size='10' color='SpringGreen'>正确！</font><br>"));
            rightremove();
        }
    }

    // 更新统计信息
    double hegerate = (1 - static_cast<double>(ngImages) / totalImages) * 100;
    QString str1 = QString::number(hegerate, 'f', 1);
    ui->lineBoxIndex_6->setText(str1);
    ui->ngnum->setText(QString("%1").arg(ngImages));
    ui->imagenum->setText(QString("%1").arg(totalImages));

    auto end = std::chrono::high_resolution_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start).count();
    ui->speedLabel->setText(QString("检测耗时 %1 毫秒").arg(duration));

    j++;
}

/**
 * @brief 字库匹配检测槽函数
 * @param image 输入图像指针
 * @param diffbox 检测区域
 * @details 使用字符模板库进行字符数量匹配检测
 */
void Widget::slot_readAndDetect4(cv::Mat *image, Rect2d diffbox)
{
    // 检查延迟剔除队列
    if (!removalQueue.empty() && totalImages >= removalQueue.front().second - 1) {
        qDebug() << "wrongindex" << wrongindex;
        wrongremove();
        removalQueue.pop();
    }

    currentImagesSnapshot = totalImages;
    auto start = std::chrono::high_resolution_clock::now();

    if (!image || image->empty()) {
        qDebug() << "Error: Invalid input image.";
        return;
    }


    cv::Mat croppedImage;

    imageLabel->setColor(color);

    if(judge)
    {
        j = 1;
        x++;
        judge = false;
    }

    if((j-1) % x == 0)
    {
        imageLabel->clearGreenRects();
        detectedRects.clear();
        string1.clear();
    }

    double scaleX = static_cast<double>(ui->image_undetected->width()) / image->cols;
    double scaleY = static_cast<double>(ui->image_undetected->height()) / image->rows;
    int offsetX = (ui->image_undetected->width() - scaleX * image->cols) / 2;
    int offsetY = (ui->image_undetected->height() - scaleY * image->rows) / 2;

    if(first)
    {
        QRect selectionRect1(
            static_cast<int>(diffbox.x * scaleX + offsetX),
            static_cast<int>(diffbox.y * scaleY + offsetY),
            static_cast<int>(diffbox.width * scaleX),
            static_cast<int>(diffbox.height * scaleY)
        );
        selectionRect = selectionRect1;
    }
    else
    {
        QRect selectionRect1(
            static_cast<int>(diffbox.x),
            static_cast<int>(diffbox.y),
            static_cast<int>(diffbox.width),
            static_cast<int>(diffbox.height)
        );
        selectionRect = selectionRect1;
    }

    if (selectionRect.isNull()) {
        QMessageBox::warning(this, "警告", "没有选择区域！");
        return;
    }

    xRatio = static_cast<double>(image->cols) / imageLabel->width();
    yRatio = static_cast<double>(image->rows) / imageLabel->height();

    roi = cv::Rect(
        static_cast<int>(selectionRect.left() * xRatio),
        static_cast<int>(selectionRect.top() * yRatio),
        static_cast<int>(selectionRect.width() * xRatio),
        static_cast<int>(selectionRect.height() * yRatio)
    );

    roi &= cv::Rect(0, 0, image->cols, image->rows);

    if (roi.width <= 0 || roi.height <= 0) {
        QMessageBox::warning(this, "警告", "选择区域无效！");
        return;
    }

    croppedImage = (*image)(roi);

    if (croppedImage.type() != CV_8UC3)
    {
        cv::Mat temp;
        cv::cvtColor(croppedImage, temp, cv::COLOR_GRAY2BGR);
        croppedImage = temp;
    }

    emit imgshibie(&croppedImage);

    ui->imagenum->setText(QString::number(totalImages));

    // 执行字库匹配
    QString text = ui->lineEdit_yuzhi->text();
    int number = text.toDouble();
    QString totalnum = ui->lineEdit_14->text();
    int number1 = totalnum.toInt();

    int detectnum = templatematch->run3(digitTemplates);
    QString judge = (detectnum == number1 ? "ok" : "no");
    ui->lineBoxIndex_5->setText(QString::number(detectnum));

    for (const auto& rect : detectedRects) {
        imageLabel->addSelectionRect(rect, 2);
    }
    imageLabel->update();

    if(j % x == 0)
    {
        if(judge == "no")
        {
            if ((ui->comboBox->currentIndex() == 1) || (ui->comboBox->currentIndex() == 3))
            {
                QString saveDir = selectedDir + "/ng/";
                saveImage2("jpg", saveDir);
            }

            ngImages++;
            totalImages++;
            ui->resultlabel->setText(QString("<font size='10' color='red'>错误！</font>"));

            if (wrongindex == 0)
            {
                qDebug() << "wrongindex=0, calling wrongremove immediately";
                wrongremove();
            }
            else
            {
                qDebug() << "wrongindex=" << wrongindex << ", adding to queue for delayed removal";
                removalQueue.push(std::make_pair(totalImages, totalImages + wrongindex));
            }
        }
        else
        {
            totalImages++;
            if ((ui->comboBox->currentIndex() == 2) || (ui->comboBox->currentIndex() == 3))
            {
                QString saveDir = selectedDir + "/ok/";
                saveImage2("jpg", saveDir);
            }
            ui->resultlabel->setText(QString("<font size='10' color='SpringGreen'>正确！</font><br>"));
            rightremove();
        }
    }

    double hegerate = (1 - static_cast<double>(ngImages) / totalImages) * 100;
    QString str1 = QString::number(hegerate, 'f', 1);
    ui->lineBoxIndex_6->setText(str1);
    ui->ngnum->setText(QString("%1").arg(ngImages));
    ui->imagenum->setText(QString("%1").arg(totalImages));

    auto end = std::chrono::high_resolution_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start).count();
    ui->speedLabel->setText(QString("检测耗时 %1 毫秒").arg(duration));

    j++;
}

/**
 * @brief 软触发拍照按钮点击槽函数
 * @details 发送软触发信号给相机，采集一张图像并进行识别
 */
void Widget::on_VideoShoot_clicked()
{
    if(!m_bOpenDevice)
    {
        QMessageBox::warning(this, "警告", "采集失败,请打开设备！");
        return;
    }

    std::unique_ptr<Mat> image = make_unique<Mat>();

    // 设置为软触发模式
    m_pcMyCamera->SetEnumValue("TriggerSource", 7);

    // 发送软触发
    m_pcMyCamera->CommandExecute("TriggerSoftware");

    // 读取Mat格式的图像
    *image = m_pcMyCamera->GetImage();

    // 根据旋转设置处理图像
    if (ui->comboBox_2->currentIndex() == 1)
    {
        cv::Mat rotatedImg;
        cv::rotate(*image, rotatedImg, cv::ROTATE_90_CLOCKWISE);
        *image = rotatedImg;
    }
    else if (ui->comboBox_2->currentIndex() == 2)
    {
        cv::Mat rotatedImg;
        cv::rotate(*image, rotatedImg, cv::ROTATE_90_COUNTERCLOCKWISE);
        *image = rotatedImg;
    }
    else if (ui->comboBox_2->currentIndex() == 3)
    {
        cv::Mat rotatedImg;
        cv::rotate(*image, rotatedImg, cv::ROTATE_180);
        *image = rotatedImg;
    }

    // 显示图像并进行识别
    first = true;
    QRect cvDiffbox = imageLabel->getSelectionRect();
    cv::Rect2d diffbox(cvDiffbox.x(), cvDiffbox.y(), cvDiffbox.width(), cvDiffbox.height());
    slot_displayAndDetect(image.get());
    slot_readAndDetect(image.get(), diffbox);
}

/**
 * @brief 连续拍照按钮点击槽函数
 * @details 启动工作线程，进入连续采集识别模式
 */
void Widget::on_ReShoot_clicked()
{
    if(!m_bOpenDevice)
    {
        QMessageBox::warning(this, "警告", "采集失败,请打开设备！");
        return;
    }

    // 设置阈值
    int number = ui->lineEdit_yuzhi->text().toDouble();
    emit ssim(number);

    // 设置延时
    QString text = ui->lineEdit_4->text();
    emit sendDataTo(text);

    // 设置为软触发模式
    m_pcMyCamera->SetEnumValue("TriggerSource", 7);

    QMessageBox::warning(this, "提示", "先画识别框再画定位框！画完请不要关闭弹出窗口");

    if(!m_bOpenDevice)
    {
        QMessageBox::warning(this, "警告", "请先打开相机！");
        return;
    }

    // 启动工作线程
    if(!myThread->isRunning())
    {
        myThread->start();
    }
}

/**
 * @brief 曝光值变化槽函数
 * @param value 新的曝光值
 */
void Widget::onSpinBoxValueChanged(int value)
{
    exposureValue = value;
}

/**
 * @brief 显示主窗口
 */
void Widget::showscreen()
{
    // 读取配置文件
    QSettings *configIniRead = new QSettings("D:\\SystemInifiles\\ConfigName.ini", QSettings::IniFormat);
    configIniRead->setIniCodec("GBK");
    delete configIniRead;

    setWindowIcon(QIcon(":/2.png"));
    setWindowTitle(tr("识别系统"));
    this->show();
}

/**
 * @brief 曝光确定按钮点击槽函数
 * @details 设置相机曝光值
 */
void Widget::on_sureButton_clicked()
{
    if (m_bOpenDevice == false)
    {
        QMessageBox::warning(this, "警告", "未打开相机，无法设置曝光！");
        return;
    }
    else
    {
        int exposureValue = ui->spinBox->value();
        qDebug() << "SetExposureTime:" << m_pcMyCamera->SetFloatValue("ExposureTime", exposureValue);
    }
}

/**
 * @brief 保存模板图像按钮点击槽函数
 * @details 提取当前选择区域，分割字符并保存为模板
 */
void Widget::on_Saveimage_clicked()
{
    // 获取程序运行目录
    QString currentPath = QDir::currentPath();
    qDebug() << "Current Path: " << currentPath;

    // 删除所有.png文件
    QDir dir(currentPath);
    QFileInfoList files = dir.entryInfoList(QStringList() << "*.png" << "*.PNG", QDir::Files);

    foreach (const QFileInfo &fileInfo, files) {
        QString filePath = fileInfo.absoluteFilePath();
        qDebug() << "Found file: " << filePath;

        if (QFile::remove(filePath)) {
            qDebug() << "Successfully removed: " << filePath;
        }
    }

    // 获取图像处理参数
    bool ok1;
    int width_min = ui->lineEdit_5->text().toInt(&ok1);
    int width_max = ui->lineEdit_9->text().toInt(&ok1);
    int height_min = ui->lineEdit_10->text().toInt(&ok1);
    int height_max = ui->lineEdit_11->text().toInt(&ok1);
    int block_size1 = ui->lineEdit_13->text().toInt(&ok1);
    int kernelsize = ui->lineEdit_15->text().toInt(&ok1);
    int horizontalKernel = ui->lineEdit_18->text().toInt(&ok1);
    int verticalKernel = ui->lineEdit_19->text().toInt(&ok1);
    int fixedcols = ui->lineEdit_16->text().toInt(&ok1);
    int fixedrows = ui->lineEdit_17->text().toInt(&ok1);

    // 发送参数给模板匹配对象
    emit caijianchicun(width_min, width_max, height_min, height_max, block_size1,
                       fixedcols, fixedrows, horizontalKernel, verticalKernel);
    emit kernal(kernelsize);

    // 保存模板图像
    saveImage("bmp", QDir::currentPath() + "/myImage/");

    cv::Mat muban = cv::imread("muban.png");
    templatematch->extractDigits(muban, digitTemplates);

    // 保存分割后的字符图像
    for (size_t i = 0; i < digitTemplates.size(); ++i) {
        std::stringstream ss;
        ss << (i + 1) << ".png";
        std::string filename = ss.str();
        cv::imwrite(filename, digitTemplates[i]);
    }
}

/**
 * @brief 获取目标字符串
 * @return QString 目标字符串
 */
QString Widget::setdatetime()
{
    QString datetime = ui->dateEdit->toPlainText();
    return datetime;
}

/**
 * @brief PLC连接按钮点击槽函数
 * @details 连接到西门子PLC
 */
void Widget::on_ConnectpushButton_clicked()
{
    QByteArray ad(ui->lineEdit->text().toUtf8());
    Address = ad.data();

    int tmp = client->ConnectTo(Address, 0, 1);

    if(tmp == 0)
    {
        QMessageBox::information(this, "success", "PLC连接成功");
    }
    else
    {
        QMessageBox::critical(this, "error", "PLC连接失败");
    }
}

/**
 * @brief PLC断开按钮点击槽函数
 */
void Widget::on_DisconnectpushButton_clicked()
{
    int tmp = client->Disconnect();

    if(tmp == 0)
    {
        QMessageBox::information(this, "success", "PLC断开成功");
    }
    else
    {
        QMessageBox::critical(this, "error", "PLC断开失败");
    }
}

/**
 * @brief 写入拍照时间按钮点击槽函数
 * @details 向PLC DB1.924写入DWORD值（拍照时间）
 */
void Widget::on_WriteVDpushButton_clicked()
{
    if(!client->Connected()) {
        return;
    }

    uint32_t value = ui->lineEdit_6->text().toUInt();
    byte v_data[4] = {0};

    // 大小端转换
    v_data[3] = (unsigned char)(0xFF & value);
    v_data[2] = (unsigned char)((0xFF00 & value) >> 8);
    v_data[1] = (unsigned char)((0xFF0000 & value) >> 16);
    v_data[0] = (unsigned char)((0xFF000000 & value) >> 24);

    // 写入DB1.924
    int tmp = client->WriteArea(S7AreaDB, 1, 924, 4, S7WLDWord, v_data);
    if(tmp != 0)
    {
        QMessageBox::warning(this, "error", "设置失败");
    }
    else
    {
        QMessageBox::information(this, "success", "设置成功");
        qDebug() << "paizhaoshijian" << tmp;
    }
}

/**
 * @brief 写入延时按钮点击槽函数
 * @details 向PLC DB1.920写入DWORD值（延时时间）
 */
void Widget::on_WriteVDpushButton_2_clicked()
{
    if(!client->Connected()) {
        return;
    }

    uint32_t value2 = ui->lineEdit_7->text().toUInt();
    byte delay_data[4] = {0};

    // 大小端转换
    delay_data[3] = (unsigned char)(0xFF & value2);
    delay_data[2] = (unsigned char)((0xFF00 & value2) >> 8);
    delay_data[1] = (unsigned char)((0xFF0000 & value2) >> 16);
    delay_data[0] = (unsigned char)((0xFF000000 & value2) >> 24);

    // 写入DB1.920
    int tmp2 = client->WriteArea(S7AreaDB, 1, 920, 4, S7WLDWord, delay_data);
    if(tmp2 != 0)
    {
        QMessageBox::warning(this, "error", "设置失败");
    }
    else
    {
        QMessageBox::information(this, "success", "设置成功");
    }
}

/**
 * @brief 写入延时时间按钮点击槽函数
 * @details 向PLC DB1.980写入WORD值（延时时间）
 */
void Widget::on_WriteVDpushButton_3_clicked()
{
    if (!client->Connected()) {
        return;
    }

    uint16_t value4 = ui->lineEdit_8->text().toUInt();
    byte delay_time[2] = {0};

    // 大小端转换
    delay_time[1] = (unsigned char)(0xFF & value4);
    delay_time[0] = (unsigned char)((0xFF00 & value4) >> 8);

    // 写入DB1.980
    int tmp4 = client->WriteArea(S7AreaDB, 1, 980, 2, S7WLWord, delay_time);
    if (tmp4 != 0)
    {
        QMessageBox::warning(this, "error", "设置失败");
    }
    else
    {
        QMessageBox::information(this, "success", "设置成功");
    }
}

/**
 * @brief 写入批次时间按钮点击槽函数
 * @details 向PLC DB1.982写入WORD值（批次时间）
 */
void Widget::on_pushButton_8_clicked()
{
    if (!client->Connected()) {
        return;
    }

    uint16_t value5 = ui->lineEdit_20->text().toUInt();
    byte pz_time[2] = {0};

    // 大小端转换
    pz_time[1] = (unsigned char)(0xFF & value5);
    pz_time[0] = (unsigned char)((0xFF00 & value5) >> 8);

    // 写入DB1.982
    int tmp4 = client->WriteArea(S7AreaDB, 1, 982, 2, S7WLWord, pz_time);
    if (tmp4 != 0)
    {
        QMessageBox::warning(this, "error", "设置失败");
    }
    else
    {
        QMessageBox::information(this, "success", "设置成功");
    }
}

/**
 * @brief cv::Mat转换为QImage
 * @param mat 输入的cv::Mat对象
 * @return QImage 转换后的QImage对象
 */
QImage Widget::cvMatToQImage(const cv::Mat& mat)
{
    if(mat.type() == CV_8UC1)
    {
        QImage image(mat.data, mat.cols, mat.rows, static_cast<int>(mat.step),
                    QImage::Format_Grayscale8);
        return image.copy();
    }
    else if(mat.type() == CV_8UC3)
    {
        QImage image(mat.data, mat.cols, mat.rows, static_cast<int>(mat.step),
                    QImage::Format_RGB888);
        return image.rgbSwapped();
    }
    else if(mat.type() == CV_8UC4)
    {
        QImage image(mat.data, mat.cols, mat.rows, static_cast<int>(mat.step),
                    QImage::Format_ARGB32);
        return image.copy();
    }
    else
    {
        qDebug() << "ERROR: Mat could not be converted to QImage.";
        return QImage();
    }
}

/**
 * @brief 取消按钮点击槽函数
 * @details 停止线程，清空所有显示和统计数据
 */
void Widget::on_cancel_clicked()
{
    detectedRects.clear();
    selectionRect1 = QRect();
    imageLabel->clearGreenRects();
    imageLabel->setColor(1);
    myThread->stopTracking();

    if(cameraThread)
    {
        cameraThread->forceStop();
        cameraThread->stopTracking();
    }

    imageLabel->update();
    first = false;
    x = 1;
    imageLabel->clearSelection();
    j = 1;
    judge = false;

    // 清空所有标签
    ui->resultlabel->clear();
    imageLabel->clear();
    ui->image_undetected->clear();
    ui->imagenum->clear();
    ui->ngnum->clear();
    ui->resultlabel_2->clear();
    ui->resultlabel_3->clear();
    ui->speedLabel->clear();

    ngImages = 0;
    totalImages = 0;
    digitTemplates.clear();
}




bool Widget::isChineseChar(unsigned char c)
{
    return (c & 0x80) != 0;
}

bool Widget::isAlnumOrChinese(char c)
{
    return std::isalnum(static_cast<unsigned char>(c)) || isChineseChar(static_cast<unsigned char>(c));
}

/**
 * @brief 目标字符确定按钮点击槽函数
 */
void Widget::on_textsure_btn_clicked()
{
    QMessageBox::information(this, "提示", "目标字符设置成功");
}

/**
 * @brief QImage转换为cv::Mat指针
 * @param image 输入的QImage对象
 * @return cv::Mat* 转换后的Mat指针
 */
Mat* Widget::QImageToMat(const QImage &image)
{
    cv::Mat *mat = nullptr;
    if (image.isNull()) {
        qWarning() << "QImage is null";
        return nullptr;
    }

    qDebug() << "QImage format:" << image.format();
    switch (image.format()) {
    case QImage::Format_RGB32: {
        mat = new cv::Mat(image.height(), image.width(), CV_8UC4,
                          const_cast<uchar*>(image.bits()), image.bytesPerLine());
        cv::cvtColor(*mat, *mat, cv::COLOR_BGRA2BGR);
        break;
    }
    case QImage::Format_ARGB32: {
        mat = new cv::Mat(image.height(), image.width(), CV_8UC4,
                          const_cast<uchar*>(image.bits()), image.bytesPerLine());
        cv::cvtColor(*mat, *mat, cv::COLOR_BGRA2BGR);
        break;
    }
    case QImage::Format_RGB888: {
        mat = new cv::Mat(image.height(), image.width(), CV_8UC3,
                          const_cast<uchar*>(image.bits()), image.bytesPerLine());
        cv::cvtColor(*mat, *mat, cv::COLOR_RGB2BGR);
        break;
    }
    case QImage::Format_Grayscale8: {
        mat = new cv::Mat(image.height(), image.width(), CV_8UC1,
                          const_cast<uchar*>(image.bits()), image.bytesPerLine());
        cv::cvtColor(*mat, *mat, cv::COLOR_RGB2BGR);
        break;
    }
    default: {
        qWarning() << "QImage format not handled in switch:" << image.format();
        break;
    }
    }

    if (!mat || mat->empty()) {
        qWarning() << "Failed to convert QImage to cv::Mat";
        return nullptr;
    }
    return mat;
}

/**
 * @brief 延时确定按钮点击槽函数
 * @details 设置相机采集延时
 */
void Widget::on_delayButton_clicked()
{
    QString text = ui->lineEdit_4->text();
    emit sendDataTo(text);
    QMessageBox::information(this, "提示", "相机延时设置成功");
}

/**
 * @brief 清空结果标签槽函数
 */
void Widget::slot_clearResultLabel()
{
    ui->resultlabel_2->clear();
    allResults = "";
}

/**
 * @brief 窗口关闭事件
 * @param event 关闭事件对象
 * @details 关闭时保存设置，销毁所有OpenCV窗口
 */
void Widget::closeEvent(QCloseEvent *event)
{
    cv::destroyAllWindows();
    saveSettings();
    event->accept();
}

/**
 * @brief 图像参数确定按钮点击槽函数
 * @details 设置模板匹配的图像处理参数
 */
void Widget::on_pushButton_clicked()
{
    bool ok1;
    int width_min = ui->lineEdit_5->text().toInt(&ok1);
    int width_max = ui->lineEdit_9->text().toInt(&ok1);
    int height_min = ui->lineEdit_10->text().toInt(&ok1);
    int height_max = ui->lineEdit_11->text().toInt(&ok1);
    int block_size1 = ui->lineEdit_13->text().toInt(&ok1);
    int kernelsize = ui->lineEdit_15->text().toInt(&ok1);
    int horizontalKernel = ui->lineEdit_18->text().toInt(&ok1);
    int verticalKernel = ui->lineEdit_19->text().toInt(&ok1);
    int fixedcols = ui->lineEdit_16->text().toInt(&ok1);
    int fixedrows = ui->lineEdit_17->text().toInt(&ok1);

    emit caijianchicun(width_min, width_max, height_min, height_max, block_size1,
                       fixedcols, fixedrows, horizontalKernel, verticalKernel);
    emit kernal(kernelsize);

    QMessageBox::information(this, "提示", "图像参数设置成功");
}

/**
 * @brief 阈值确定按钮点击槽函数
 * @details 设置相似度判断阈值
 */
void Widget::on_pushButton_3_clicked()
{
    int number = ui->lineEdit_yuzhi->text().toDouble();
    emit ssim(number);
    QMessageBox::information(this, "提示", "阈值设置成功");
}

/**
 * @brief 保存当前图像按钮点击槽函数
 * @details 打开文件保存对话框，保存当前显示的图像
 */
void Widget::on_pushButton_5_clicked()
{
    QString fileName = QFileDialog::getSaveFileName(this, "save image",
                       "C:/Users/Administrator/Desktop/",
                       "JPEG Files (*.jpg);;PNG Files (*.png)");

    if (fileName.isEmpty())
    {
        QMessageBox::information(this, "提示", "未选择保存文件！");
        return;
    }

    QFileInfo fileInfo(fileName);
    QString format = fileInfo.suffix();
    QString savePath = fileInfo.path() + "/";

    saveImage2(format, savePath);
}

/**
 * @brief 加载字库按钮点击槽函数
 * @details 支持带括号的字符格式，如"0(1)"表示0字符的第1个变体
 */
void Widget::on_pushButton_4_clicked()
{
    QString mubiaozifu = ui->dateEdit->toPlainText();
    QStringList fileNames;

    // 正则表达式：匹配"数字(数字)"或单个数字
    QRegularExpression regex(R"((\d\(\d+\))|(\d))");
    QRegularExpressionMatchIterator matchIt = regex.globalMatch(mubiaozifu);

    while (matchIt.hasNext()) {
        QRegularExpressionMatch match = matchIt.next();
        QString unit;

        if (!match.captured(1).isEmpty()) {
            unit = match.captured(1);  // 如"0(1)"
        } else {
            unit = match.captured(2);  // 如"2"
        }
        fileNames.append(unit + ".jpg");
    }

    digitTemplates.clear();

    QString dirPath = QFileDialog::getExistingDirectory(nullptr, "选择模板文件夹",
                                                      "C:/Users/Administrator/Desktop/",
                                                      QFileDialog::ShowDirsOnly);
    if (dirPath.isEmpty()) {
        return;
    }

    QDir directory(dirPath);
    QMap<QString, QString> filePathMap;
    static const QStringList filters = {"*.jpg", "*.jpeg", "*.png", "*.bmp", "*.tiff"};

    QFileInfoList fileList = directory.entryInfoList(
        filters,
        QDir::Files | QDir::NoDotAndDotDot
    );

    for (const QFileInfo& fileInfo : fileList) {
        QString fileName = fileInfo.fileName();
        if (!filePathMap.contains(fileName)) {
            filePathMap.insert(fileName, fileInfo.absoluteFilePath());
        }
    }

    // 加载图像
    for (const QString& fileName : fileNames) {
        if (filePathMap.contains(fileName)) {
            QString filePath = filePathMap[fileName];
            cv::Mat templateImg = cv::imread(
                filePath.toLocal8Bit().constData(),
                cv::IMREAD_GRAYSCALE
            );
            digitTemplates.push_back(templateImg.empty() ? cv::Mat() : templateImg);
        } else {
            digitTemplates.push_back(cv::Mat());
        }
    }
}

/**
 * @brief 选择保存文件夹按钮点击槽函数
 */
void Widget::on_pushButton_6_clicked()
{
    selectedDir = QFileDialog::getExistingDirectory(
        this,
        "选择目标文件夹",
        "C:/",
        QFileDialog::ShowDirsOnly
    );
    qDebug() << "save file path:" << selectedDir;
}

/**
 * @brief 字符总数确定按钮点击槽函数
 */
void Widget::on_pushButton_7_clicked()
{
    QMessageBox::information(this, "提示", "字符总数设置成功");
}

/**
 * @brief 清空总数统计按钮点击槽函数
 */
void Widget::on_cut_cancelButton_2_clicked()
{
    totalImages = 0;
    ngImages = 0;
    ui->ngnum->setText(QString("%1").arg(ngImages));
    ui->imagenum->setText(QString("%1").arg(totalImages));
}

/**
 * @brief 清空NG数统计按钮点击槽函数
 */
void Widget::on_cut_cancelButton_3_clicked()
{
    ngImages = 0;
    ui->ngnum->setText(QString("%1").arg(ngImages));
}

/**
 * @brief 旋转角度确定按钮点击槽函数
 * @details 设置图像旋转角度（0°、90°、180°、270°）
 */
void Widget::on_pushButton_9_clicked()
{
    int index = ui->comboBox_2->currentIndex();
    int angleValue = 0;

    switch (index) {
    case 1: angleValue = 1; break;
    case 2: angleValue = 2; break;
    case 3: angleValue = 3; break;
    default: angleValue = 0;
    }

    emit rotate(angleValue);
    QMessageBox::information(this, "提示", "旋转角度设置成功");
}

/**
 * @brief 加载设置
 * @details 从QSettings加载所有参数设置
 */
void Widget::loadSettings()
{
    QSettings settings("YourCompany", "YourApplication");

    if(settings.contains("lineEdit_6_value"))
        ui->lineEdit_6->setText(settings.value("lineEdit_6_value").toString());

    if(settings.contains("lineEdit_7_value"))
        ui->lineEdit_7->setText(settings.value("lineEdit_7_value").toString());

    if(settings.contains("lineEdit_8_value"))
        ui->lineEdit_8->setText(settings.value("lineEdit_8_value").toString());

    if(settings.contains("lineEdit_20_value"))
        ui->lineEdit_20->setText(settings.value("lineEdit_20_value").toString());

    if(settings.contains("lineEdit_12_value"))
        ui->lineEdit_12->setText(settings.value("lineEdit_12_value").toString());

    if(settings.contains("lineEdit_4_value"))
        ui->lineEdit_4->setText(settings.value("lineEdit_4_value").toString());

    if(settings.contains("lineEdit_13_value"))
        ui->lineEdit_13->setText(settings.value("lineEdit_13_value").toString());

    if(settings.contains("lineEdit_14_value"))
        ui->lineEdit_14->setText(settings.value("lineEdit_14_value").toString());

    if(settings.contains("lineEdit_15_value"))
        ui->lineEdit_15->setText(settings.value("lineEdit_15_value").toString());

    if(settings.contains("lineEdit_18_value"))
        ui->lineEdit_18->setText(settings.value("lineEdit_18_value").toString());

    if(settings.contains("lineEdit_19_value"))
        ui->lineEdit_19->setText(settings.value("lineEdit_19_value").toString());

    if(settings.contains("lineEdit_yuzhi_value"))
        ui->lineEdit_yuzhi->setText(settings.value("lineEdit_yuzhi_value").toString());

    if(settings.contains("dateEdit_value"))
        ui->dateEdit->setPlainText(settings.value("dateEdit_value").toString());

    if(settings.contains("comboBox_2_value")) {
        QString value = settings.value("comboBox_2_value").toString();
        int index = ui->comboBox_2->findText(value);
        if(index >= 0)
            ui->comboBox_2->setCurrentIndex(index);
    }

    if(settings.contains("comboBox_3_value")) {
       QString value1 = settings.value("comboBox_3_value").toString();
       int index = ui->comboBox_3->findText(value1);
       if(index >= 0)
            ui->comboBox_3->setCurrentIndex(index);
    }

    if(settings.contains("comboBox_4_value")) {
       QString value2 = settings.value("comboBox_4_value").toString();
       int index = ui->comboBox_4->findText(value2);
       if(index >= 0)
            ui->comboBox_4->setCurrentIndex(index);
    }
}

/**
 * @brief 保存设置
 * @details 保存所有参数设置到QSettings
 */
void Widget::saveSettings()
{
    QSettings settings("YourCompany", "YourApplication");

    settings.setValue("lineEdit_6_value", ui->lineEdit_6->text());
    settings.setValue("lineEdit_7_value", ui->lineEdit_7->text());
    settings.setValue("lineEdit_8_value", ui->lineEdit_8->text());
    settings.setValue("lineEdit_20_value", ui->lineEdit_20->text());
    settings.setValue("lineEdit_12_value", ui->lineEdit_12->text());
    settings.setValue("lineEdit_4_value", ui->lineEdit_4->text());
    settings.setValue("lineEdit_13_value", ui->lineEdit_13->text());
    settings.setValue("lineEdit_14_value", ui->lineEdit_14->text());
    settings.setValue("lineEdit_15_value", ui->lineEdit_15->text());
    settings.setValue("lineEdit_18_value", ui->lineEdit_18->text());
    settings.setValue("lineEdit_19_value", ui->lineEdit_19->text());
    settings.setValue("lineEdit_yuzhi_value", ui->lineEdit_yuzhi->text());
    settings.setValue("dateEdit_value", ui->dateEdit->toPlainText());
    settings.setValue("comboBox_2_value", ui->comboBox_2->currentText());
    settings.setValue("comboBox_3_value", ui->comboBox_3->currentText());
    settings.setValue("comboBox_4_value", ui->comboBox_4->currentText());
}

/**
 * @brief 设置默认值
 * @details 为所有UI控件设置初始默认值
 */
void Widget::setupDefaultValues()
{
    ui->lineEdit_6->setText("50");
    ui->lineEdit_7->setText("300");
    ui->lineEdit_8->setText("500");
    ui->lineEdit_20->setText("500");
    ui->lineEdit_18->setText("1");
    ui->lineEdit_19->setText("3");
    ui->lineEdit_16->setText("28");
    ui->lineEdit_17->setText("31");
    ui->lineEdit_12->setText("0");
    ui->lineEdit_4->setText("300");
    ui->lineEdit_13->setText("11");
    ui->lineEdit_15->setText("3");
    ui->lineEdit_14->setText("0");
    ui->lineEdit_yuzhi->setText("70");
    ui->dateEdit->setPlainText("");
    ui->comboBox_4->setCurrentText("字库匹配");
    ui->comboBox_2->setCurrentText("无旋转");
    ui->comboBox_3->setCurrentText("间歇触发模式");
}


void Widget::on_CloseCamera_clicked()
{
    if(myThread->isRunning())
    {
        myThread->requestInterruption();
        myThread->wait();
    }
    if(m_pcMyCamera)
    {
        m_pcMyCamera->Close();
        delete m_pcMyCamera;
        m_pcMyCamera = NULL;
        m_bOpenDevice = false;
    }
    //清空文本并将文本置0
    ui->resultlabel->clear();
    imageLabel->clear();
    ui->image_undetected->clear();
    ui->imagenum->clear();
    ui->ngnum->clear();
    //    ui->ocrResult->clear();
    ui->resultlabel_2->clear();
    ui->speedLabel->clear();
    ngImages=0;
    totalImages=0;
    //    qDebug()<<"totaltime"<<totalTime<<"s";
    //    totalTime=0;
    // 标记相机关闭状态
    m_bOpenDevice = false;
    ui->statusLabel->setText("相机已关闭");
}


void Widget::on_plcbtn_clicked()
{
    j=1;
    ui->image_undetected->clear();
    ui->imagenum->clear();
    ui->ngnum->clear();
    //    ui->ocrResult->clear();
    ui->resultlabel_2->clear();
    ui->speedLabel->clear();
    ngImages=0;
    totalImages=0;

    if (!m_bOpenDevice)
    {
        QMessageBox::warning(this, "警告", "采集失败,请打开设备！");
        return;
    }

    if (!isCollecting)
    {
        cv::Mat muban = cv::imread("muban.png");

        // 显示状态信息
        ui->statusLabel->setText("正在进行外部触发采集...");
        // 更改按钮文本
        ui->plcbtn->setText("停止运行");

        // 设置为触发沿触发模式
        m_pcMyCamera->SetEnumValue("TriggerSource", 0);

        // 创建并启动相机线程
        cameraThread = new CameraThread(this, m_pcMyCamera);
        connect(this,&Widget::rotate,cameraThread,&CameraThread::receiveangle1);

        connect(cameraThread, &CameraThread::signal_cleanlabel,this,&Widget::slot_clearResultLabel);
        connect(cameraThread, &CameraThread::signal_messImage, this, &Widget::slot_displayAndDetect);


        QObject::connect(cameraThread, &CameraThread::signal_sendForDetection, this, [this](cv::Mat* img, Rect2d rect) {
            if (ui->comboBox_4->currentIndex() == 2) {
                this->slot_readAndDetect(img, rect);       //OCR

            } else if(ui->comboBox_4->currentIndex() == 0) {
                this->slot_readAndDetect3(img, rect);      //模板匹配

            }
            else if(ui->comboBox_4->currentIndex() == 1){
                this->slot_readAndDetect4(img, rect);     //字库匹配

            }


        });


        connect(this,&Widget::jiancestring,templatematch,&TemplateMatch::jianceshibiestr);
        connect(this,&Widget::sendDataTo,cameraThread,&CameraThread::received);
        connect(this,&Widget::imgmuban,templatematch,&TemplateMatch::recemuban);
        connect(this,&Widget::caijianchicun,templatematch,&TemplateMatch::caijiansize);
        int number = ui->lineEdit_yuzhi->text().toDouble();
        emit ssim(number);
        emit rotate(angle);
        //用户选择追踪算法
//        QString choice=ui->comboBox_2->currentText();
//        emit choiceto(choice);

        //用户输入要识别的框数量
//        bool ok;
//        x=ui->lineEdit_shibie->text().toInt(&ok);
//        emit shibienum(x);

        QString text = ui->lineEdit_4->text();//延时
        emit sendDataTo(text);

        QString input=ui->dateEdit->toPlainText();
        String targetstring1=input.toStdString();
        //        QMessageBox::warning(this,"sasas",input);
        emit jiancestring(targetstring1);

        //确定裁剪尺寸
        bool ok1;
        int width_min=ui->lineEdit_5->text().toInt(&ok1);
        int width_max=ui->lineEdit_9->text().toInt(&ok1);
        int height_min=ui->lineEdit_10->text().toInt(&ok1);
        int height_max=ui->lineEdit_11->text().toInt(&ok1);
        int block_size1=ui->lineEdit_13->text().toInt(&ok1);
//        int block_size2=ui->lineEdit_14->text().toInt(&ok1);
        int kernelsize=ui->lineEdit_15->text().toInt(&ok1);
        int horizontalKernel=ui->lineEdit_18->text().toInt(&ok1);
        int verticalKernel=ui->lineEdit_19->text().toInt(&ok1);
        int fixedcols=ui->lineEdit_16->text().toInt(&ok1);
        int fixedrows=ui->lineEdit_17->text().toInt(&ok1);

        emit caijianchicun(width_min,width_max,height_min,height_max,block_size1,fixedcols,fixedrows,horizontalKernel,verticalKernel);
        emit kernal(kernelsize);
        cameraThread->start();
        isCollecting = true;
    }
    else
    {
        // 恢复按钮文本
        ui->plcbtn->setText("触发采集");
        cameraThread->stopTracking();
        if(m_pcMyCamera)
        {
            m_pcMyCamera->Close();
            delete m_pcMyCamera;
            m_pcMyCamera = NULL;
            m_bOpenDevice = false;
        }
        on_HandwareDetect_clicked();
        isCollecting = false;
    }
}


//检测相机
void Widget::on_HandwareDetect_clicked()
{
    if(m_bOpenDevice)
    {
        QMessageBox::warning(this, "警告", "相机已连接！");
        return;
    }

    // 查找设备
    memset(&m_stDevList, 0, sizeof(MV_CC_DEVICE_INFO_LIST));
    int nRet = CMvCamera::EnumDevices(MV_GIGE_DEVICE | MV_USB_DEVICE, &m_stDevList);
    if (MV_OK != nRet || m_stDevList.nDeviceNum == 0)
    {
        QMessageBox::warning(this, "警告", "未找到相机设备！");
        return;
    }

    // 打开设备
    m_pcMyCamera = new CMvCamera;
    if(m_pcMyCamera == nullptr)
    {
        return;
    }

    // 假设只有一个相机，直接打开第一个设备
    int nIndex = 0;
    nRet = m_pcMyCamera->Open(m_stDevList.pDeviceInfo[nIndex]);
//    qDebug() << "Connect:" << nRet;
    if(MV_OK != nRet)
    {
        delete m_pcMyCamera;
        m_pcMyCamera = nullptr;
        QMessageBox::warning(this, "警告", "打开设备失败！");
        return;
    }
    else
    {
        ui->statusLabel->setText("相机已打开");
        QMessageBox::information(this, "提示", "相机打开成功！");
    }


    // 设置为触发模式
    m_pcMyCamera->SetEnumValue("TriggerMode", 1);
    // 设置触发源为编码器触发
    m_pcMyCamera->SetEnumValue("TriggerSource", 0);
    // 设置默认曝光时间
    m_pcMyCamera->SetFloatValue("ExposureTime", 500);
    m_pcMyCamera->SetFloatValue("TriggerDelay",0);
    // 开启相机采集
    m_pcMyCamera->RegisterImageCallBack();
    m_pcMyCamera->StartGrabbing();
    //        connect(cameraThread,&CameraThread::threaderror,this,&Widget::onthreaderrormessage);

    myThread->getCameraPtr(m_pcMyCamera);
    myThread->getImagePtr(myImage);

    m_bOpenDevice = true;
}

//PLC模式选择
void Widget::on_plcmodebtn_clicked()
{
    PLCmode=ui->comboBox_3->currentIndex();
    if (!client->Connected()) { // 未连接则不执行
        QMessageBox::warning(this, "警告", "PLC未连接！");
        return;
    }

    if (PLCmode==0) {
        uint8_t value = 0;

        byte mode_data[1] = {0}; // Buffer to hold the data to write to PLC

        // 设置要写入的字节
        mode_data[0] = (unsigned char)(0xFF & value);

        // 写入DB1的1032位置，写入1个字节
        int tmp2 = client->WriteArea(S7AreaDB, 1, 1032, 1, S7WLByte, mode_data); // 使用S7WLByte确保只写入1个字节
        QMessageBox::information(this, "提示", "连续模式设置成功");

    }
    else if (PLCmode==1){
        uint8_t value = 1;

        byte mode_data[1] = {0}; // Buffer to hold the data to write to PLC

        // 设置要写入的字节
        mode_data[0] = (unsigned char)(0xFF & value);

        // 写入DB1的1032位置，写入1个字节
        int tmp2 = client->WriteArea(S7AreaDB, 1, 1032, 1, S7WLByte, mode_data); // 使用S7WLByte确保只写入1个字节
        QMessageBox::information(this, "提示", "间歇模式设置成功");
    }
}

//模板匹配参数设置
void Widget::on_pushButton_2_clicked()
{
    //确定裁剪尺寸
    bool ok1;
    int width_min=ui->lineEdit_5->text().toInt(&ok1);
    int width_max=ui->lineEdit_9->text().toInt(&ok1);
    int height_min=ui->lineEdit_10->text().toInt(&ok1);
    int height_max=ui->lineEdit_11->text().toInt(&ok1);
    int block_size1=ui->lineEdit_13->text().toInt(&ok1);
//    int block_size2=ui->lineEdit_14->text().toInt(&ok1);
    int kernelsize=ui->lineEdit_15->text().toInt(&ok1);
    int horizontalKernel=ui->lineEdit_18->text().toInt(&ok1);
    int verticalKernel=ui->lineEdit_19->text().toInt(&ok1);
    int fixedcols=ui->lineEdit_16->text().toInt(&ok1);
    int fixedrows=ui->lineEdit_17->text().toInt(&ok1);

    emit caijianchicun(width_min,width_max,height_min,height_max,block_size1,fixedcols,fixedrows,horizontalKernel,verticalKernel);
    emit kernal(kernelsize);
    QMessageBox::warning(this,"提示","模板尺寸设置成功");
}


//剔除位置设置
void Widget::on_eliminatebutton_clicked()
{
    wrongindex = ui->lineEdit_12->text().toInt();
    QMessageBox::information(this, "提示", "剔除位置设置成功");
}
