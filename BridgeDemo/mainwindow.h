#ifndef MAINWINDOW_H
#define MAINWINDOW_H

#include <QMainWindow>
#include <QString>
#include <QVector>
#include <QThread>
#include <QLibrary>
#include <array>

// 包含数据结构定义
#include "LidarPacketStruct.h"
#include "common/pointxyz.h"
#include "BridgeSimulatorAPI.h"
// ❌ 移除了旧的 BridgeDetectionNode.h
#include "BerthDetectionNode.h" // ✅ 引入新的泊位检测 Node
// 解析类头文件
#include "PcapngReader.h"
#include "UdpDispatcher.h"
#include "Ls400Parser.h"
#include "Ls400Worker.h"

// ====== ✨ 视频流相关头文件 ======
#include "RtpParserH264.h"
#include "VideoWorker.h"

// ✨ 加在这里：引入我们自定义的画板头文件
#include "RadarViewWidget.h"

#include "MultiLidarSyncNode.h"

// ====== ✨ 新增：视频时间戳同步代理类 ======
// 这个类负责把 RtpParser 解出来的时间戳，和 VideoWorker 解出来的图像“重新绑定”在一起
class VideoSyncProxy : public QObject {
    Q_OBJECT
public:
    explicit VideoSyncProxy(VideoWorker* worker, QObject* parent = nullptr)
        : QObject(parent), m_worker(worker) {
        // 使用 DirectConnection 确保在同一个调用栈中处理，防止多线程时间戳错位
        connect(m_worker, &VideoWorker::frameReady, this, &VideoSyncProxy::onInternalFrameReady, Qt::DirectConnection);
    }

signals:
    // 转发带时间戳的图像信号
    void frameDecoded(const QImage &img, double timestamp);

public slots:
    // 接收来自 RtpParser 的带时间戳数据
    void processNal(const QByteArray &nal, double timestamp) {
        m_currentTs = timestamp;  // 暂存时间戳
        m_worker->handleNal(nal); // 呼叫原始工人干活
    }

private slots:
    void onInternalFrameReady(const QImage &img) {
        emit frameDecoded(img, m_currentTs); // 工人干完活，把图像和时间戳一起发出去
    }

private:
    VideoWorker* m_worker;
    double m_currentTs = 0.0;
};


// --- 1. 函数指针定义 ---
typedef void (*InitFunc)();
typedef void (*StartFunc)();
typedef void (*StopFunc)();
typedef void (*PushLidarFunc)(double, C_LidarPoint*, int);

QT_BEGIN_NAMESPACE
namespace Ui { class MainWindow; }
QT_END_NAMESPACE

class MainWindow : public QMainWindow
{
    Q_OBJECT

public:
    MainWindow(QWidget *parent = nullptr);
    ~MainWindow();

    // ✅ 修改 1：泊位检测的静态回调函数 (供 DLL/Node 传回数据)
    static void myBerthCallback(bool is_detected, float cx, float cy, float l, float w, float angle);

signals:
    // ✅ 修改 2：泊位检测的数据接收信号 (用于跨线程更新 UI)
    void berthDataReceived(bool is_detected, float cx, float cy, float l, float w, float angle);

private slots:
    // ✅ 修改 3：UI 更新槽函数 (参数变更为泊位尺寸)
    void updateUI(bool is_detected, float cx, float cy, float l, float w, float angle);

    void on_btnSelectFile_clicked();
    void on_btnStart_clicked();
    void on_btnStop_clicked();
    void onCloudReady(const QVector<M_PointXYZI> &cloud, double ts);
    void onMultiLidarReady(int index, const QVector<M_PointXYZI> &cloud, double ts);

    // ✨ 新增：接收带时间戳的成品图像
    void onImageDecoded(const QImage &img, double ts);

private:
    void loadAlgorithmDll();

    Ui::MainWindow *ui;
    static MainWindow* s_instance;
    QString m_pcapFilePath;

    QLibrary      m_algoLib;
    InitFunc      m_initFunc      = nullptr;
    StartFunc     m_startFunc     = nullptr;
    StopFunc      m_stopFunc      = nullptr;

    PcapngReader  *m_reader       = nullptr;
    UdpDispatcher *m_dispatcher   = nullptr;
    QThread       *m_pcapThread   = nullptr;

    // 5路雷达组件
    QVector<Ls400Parser*> m_parsers;
    QVector<Ls400Worker*> m_workers;

    // ✨ 1路视频流组件
    RtpParserH264* m_videoParser = nullptr;
    VideoWorker* m_videoWorker = nullptr;
    VideoSyncProxy* m_videoProxy = nullptr;

    // ✅ 调度节点实例指针 (正确保留)
    usv::BerthDetectionNode* m_berthNode = nullptr;

    usv::MultiLidarSyncNode* m_lidarSyncNode = nullptr;

    // ✨ 加在这里：声明我们用于画板缓存的两个变量
    std::array<QVector<QPointF>, 5> m_pointsByLidar{};
    QVector<QPointF> m_currentPoints;
    BerthBox m_currentBox;

    std::array<int, 5> m_lidarFrameCounts{};
    std::array<double, 5> m_lidarLastTimestamps{};
};

#endif // MAINWINDOW_H
