#include <QDateTime>

#include <QMainWindow>
#include <QFileDialog>
#include <QMessageBox>
#include <QDebug>
#include <QHostAddress>
#include <QLibrary>
#include <QTimer>
#include <atomic>
#include <cmath>

// ❌ 删除了 #include <opencv2/opencv.hpp>
// ✨ 引入我们自己的画板控件
#include "RadarViewWidget.h"

#include "mainwindow.h"
#include "ui_mainwindow.h"
#include "CommunicationManager.h"
#include "RsLidarParser.h"
#include "RsLidarWorker.h"
#include "BridgeSimulatorAPI.h"
#include "LidarPacketStruct.h"
#include "common/pointxyz.h"
#include "SyncedLidarTypes.h"
#include "LidarExtrinsics210.h"

// 🌟 增加全局计数器，用于监控是否真的有数据流出
static std::atomic<int> g_total_frames_received{0};

namespace {
static QVector<QPointF> ToTopView2DIn210(int lidar_index, const usv::LidarFrame& lf) {
    QVector<QPointF> out;
    out.reserve(static_cast<int>(lf.points.size()));

    const Eigen::Matrix4d T = usv::LidarExtrinsics210::T_Lidar_To_210(lidar_index);
    for (const auto& pt : lf.points) {
        Eigen::Vector4d p(pt.x, pt.y, pt.z, 1.0);
        Eigen::Vector4d q = T * p;
        out.push_back(QPointF(q.x(), q.y()));
    }
    return out;
}
}

QT_BEGIN_NAMESPACE
MainWindow* MainWindow::s_instance = nullptr;

MainWindow::MainWindow(QWidget *parent)
    : QMainWindow(parent)
    , ui(new Ui::MainWindow)
{
    ui->setupUi(this);
    this->resize(1200, 800);

    // 1. 注册跨线程传输的类型
    qRegisterMetaType<QHostAddress>("QHostAddress");
    qRegisterMetaType<QVector<M_PointXYZI>>("QVector<M_PointXYZI>");
    qRegisterMetaType<TimedFrame<QVector<M_PointXYZI>>>("TimedFrame<QVector<M_PointXYZI>>");

    // 2. 实例化算法调度节点
    m_berthNode = new usv::BerthDetectionNode();
    s_instance = this;

    // 绑定 DLL 计算结果回调到 MainWindow
    m_berthNode->setResultCallback(MainWindow::myBerthCallback);

    // --- 步骤 1. 加载 DLL ---
    loadAlgorithmDll();

    // 连接泊位数据接收信号到 UI 刷新槽函数
    connect(this, &MainWindow::berthDataReceived, this, &MainWindow::updateUI, Qt::QueuedConnection);

    ui->textBrowserLog->append("<b>系统就绪。当前模式：【混合品牌雷达流水线 (LS + RS)】</b>");

    // --- 步骤 2. 实例化基础收发器 ---
    m_reader = new PcapngReader();
    m_dispatcher = new UdpDispatcher(this);
    connect(m_reader, &PcapngReader::udpPacket, m_dispatcher, &UdpDispatcher::dispatch, Qt::BlockingQueuedConnection);
    connect(m_dispatcher, &UdpDispatcher::unroutedPacket, this, [this](const QHostAddress &ip, quint16 port, int len) {
        ui->textBrowserLog->append(QString("<font color='orange'>⚠️ 未路由UDP：%1:%2 len=%3</font>")
                                   .arg(ip.toString()).arg(port).arg(len));
    });

    // --- 步骤 2.1 启动 5 路雷达时间同步节点（topic_lidar_0..4 -> topic_lidar_synced_5）---
    // 注意：pcap 离线回放时各路帧时间戳可能存在固定偏置/抖动，阈值过小会导致一直匹配不到完整 5 路集合，UI 看起来“什么也不显示”。
    // 部分同步：至少 3 路（含 ref=0）即可发布同步包。
    m_lidarSyncNode = new usv::MultiLidarSyncNode(0.20, 100, 0, 3);
    m_lidarSyncNode->init();

    // UI 叠加显示使用“时间同步后的 5 路数据”，并统一变换到 210 坐标系后再绘制。
    {
        auto& comm = usv_framework::CommunicationManager::instance();
        comm.getChannel<usv::SyncedLidar5Package>("topic_lidar_synced_5")
            ->subscribe([this](usv::SyncedLidar5PackagePtr pkg) {
                if (!pkg) return;
                static int s_sync_count = 0;
                ++s_sync_count;
                const int sync_count = s_sync_count;

                std::array<QVector<QPointF>, 5> points_by_lidar{};
                for (int i = 0; i < 5; ++i) {
                    const auto& lf = pkg->lidars[i];
                    if (!lf) continue;
                    points_by_lidar[i] = ToTopView2DIn210(i, *lf);
                }

                QMetaObject::invokeMethod(
                    this,
                    [this, points_by_lidar, sync_count]() {
                        m_pointsByLidar = points_by_lidar;
                        if (sync_count == 1 || sync_count % 10 == 0) {
                            ui->textBrowserLog->append(
                                QString("<font color='green'>🧩 同步包到达：第 %1 帧（topic_lidar_synced_5）</font>").arg(sync_count));
                        }
                        ui->radarView->updateDataMulti(m_pointsByLidar, m_currentBox);
                    },
                    Qt::QueuedConnection);
            });
    }

    // 兜底：如果短时间内同步节点匹配不到完整 5 路集合，仍然用“各路原始帧(未同步)”做叠加显示，避免界面空白。
    // 一旦同步包开始产出，上面的订阅会覆盖这里的显示刷新。
    {
        auto& comm = usv_framework::CommunicationManager::instance();
        for (int i = 0; i < 5; ++i) {
            const std::string topic = "topic_lidar_" + std::to_string(i);
            comm.getChannel<usv::LidarFrame>(topic)->subscribe([this, i](usv::LidarFramePtr lf) {
                if (!lf) return;
                const QVector<QPointF> pts = ToTopView2DIn210(i, *lf);
                const double ts = lf->timestamp;
                QMetaObject::invokeMethod(this, [this, i, pts, ts]() {
                    m_pointsByLidar[i] = pts;
                    m_lidarFrameCounts[i]++;
                    m_lidarLastTimestamps[i] = ts;
                    ui->radarView->updateDataMulti(m_pointsByLidar, m_currentBox);
                }, Qt::QueuedConnection);
            });
        }
    }

    // 诊断：周期性输出各路最近时间戳与计数，帮助判断“为何无法同步出 5 路包”。
    {
        QTimer* diagTimer = new QTimer(this);
        diagTimer->setInterval(1000);
        connect(diagTimer, &QTimer::timeout, this, [this]() {
            // 只要任意一路有数据，就开始报；避免空跑刷屏。
            int sum = 0;
            for (int i = 0; i < 5; ++i) sum += m_lidarFrameCounts[i];
            if (sum == 0) return;

            const double t0 = m_lidarLastTimestamps[0];
            QString msg = QString("<font color='gray'>🕒 LidarTS: "
                                  "c0=%1 t0=%2 | c1=%3 dt1=%4 | c2=%5 dt2=%6 | c3=%7 dt3=%8 | c4=%9 dt4=%10</font>")
                              .arg(m_lidarFrameCounts[0]).arg(t0, 0, 'f', 3)
                              .arg(m_lidarFrameCounts[1]).arg(m_lidarLastTimestamps[1] - t0, 0, 'f', 3)
                              .arg(m_lidarFrameCounts[2]).arg(m_lidarLastTimestamps[2] - t0, 0, 'f', 3)
                              .arg(m_lidarFrameCounts[3]).arg(m_lidarLastTimestamps[3] - t0, 0, 'f', 3)
                              .arg(m_lidarFrameCounts[4]).arg(m_lidarLastTimestamps[4] - t0, 0, 'f', 3);
            ui->textBrowserLog->append(msg);

            // 如果某些路一直为 0，给出明确提示（避免用户以为是“同步算法问题”）。
            static int s_warned = 0;
            if (s_warned < 5) {
                QStringList missing;
                for (int i = 0; i < 5; ++i) {
                    if (m_lidarFrameCounts[i] == 0) missing << QString::number(i);
                }
                if (!missing.isEmpty()) {
                    ++s_warned;
                    ui->textBrowserLog->append(
                        QString("<font color='red'>❗ 同步包无法生成：通道 %1 没有收到任何点云帧（c=0）。请检查 pcap 里是否存在对应 IP/端口，或看橙色“未路由UDP”提示。</font>")
                        .arg(missing.join(",")));
                }
            }
        });
        diagTimer->start();
    }

    // ==========================================================
    // 📡 5 路雷达配置表
    // ==========================================================
    struct LidarConfig {
        QString ip;
        int port;
        QString brand;
    };

    QVector<LidarConfig> lidar_configs = {
        {"192.168.1.210", 2369, "LS"}, // 镭神 LS400
        {"192.168.1.211", 2369, "LS"}, // 镭神 LS400
        {"192.168.1.201", 6699, "RS"}, // 速腾 Helios
        {"192.168.1.213", 2369, "RS"}, // 速腾 Helios
        {"192.168.1.214", 2369, "RS"}  // 速腾 Helios
    };

    // 动态生成 5 条流水线
    for(int i = 0; i < lidar_configs.size(); ++i) {
        QString current_ip = lidar_configs[i].ip;
        int current_port = lidar_configs[i].port;
        QString current_brand = lidar_configs[i].brand;

        if (current_brand == "RS") {
            // --- 建立速腾 (Robosense) 流水线 ---
            RsLidarParser* rs_parser = new RsLidarParser(QHostAddress(current_ip), current_port, this);
            RsLidarWorker* rs_worker = new RsLidarWorker(this);

            // Robosense 一般需要同时喂 MSOP(点云) 与 DIFOP(配置) 包；否则在 wait_for_difop=true 时可能一直不出点云。
            m_dispatcher->addRule(QHostAddress(current_ip), current_port, rs_parser, &RsLidarParser::inputPacket);
            m_dispatcher->addRule(QHostAddress(current_ip), 7788, rs_parser, &RsLidarParser::inputPacket);

            // 有些数据包里 RS 的点云源端口可能是 6699（而不是配置里写的 2369），这里兼容性监听一下。
            if (current_port != 6699) {
                m_dispatcher->addRule(QHostAddress(current_ip), 6699, rs_parser, &RsLidarParser::inputPacket);
            }
            connect(rs_parser, &RsLidarParser::frameReady, rs_worker, &RsLidarWorker::handleFrame);

            if (!rs_parser->start()) {
                ui->textBrowserLog->append(QString("<font color='red'>❌ RS Parser 启动失败：IP=%1</font>").arg(current_ip));
            }

            // 速腾数据发布出口
            connect(rs_worker, &RsLidarWorker::cloudReady, this, [this, i, current_ip, current_brand](const QVector<M_PointXYZI> &cloud, double ts){
                if (cloud.isEmpty()) return;

                g_total_frames_received++;

                auto lidar_frame = std::make_shared<usv::LidarFrame>();
                lidar_frame->timestamp = ts;
                lidar_frame->point_count = cloud.size();
                lidar_frame->points.reserve(cloud.size());

                for (const auto& pt : cloud) {
                    lidar_frame->points.push_back({ pt.x, pt.y, pt.z, static_cast<float>(pt.intensity) });
                }

                // 发布每一路雷达到独立 topic，供同步节点/算法使用
                std::string topicName = "topic_lidar_" + std::to_string(i);
                usv_framework::CommunicationManager::instance().getChannel<usv::LidarFrame>(topicName)->publish(lidar_frame);

                static int lidar_counts[5] = {0, 0, 0, 0, 0};
                lidar_counts[i]++;

                // 打印日志与更新画板 (回到主线程)
                QMetaObject::invokeMethod(this, [this, i, current_brand, current_ip, count=lidar_counts[i], size=cloud.size()]() {
                    if (count == 1 || count % 10 == 0) {
                        QString lidarMsg = QString("<font color='blue'>📡 [总线 %1 | 品牌:%2 | IP:%3] 封装第 %4 帧 | 点数:%5</font>")
                                            .arg(i).arg(current_brand).arg(current_ip).arg(count).arg(size);
                        ui->textBrowserLog->append(lidarMsg);
                    }
                }, Qt::QueuedConnection);

            }, Qt::QueuedConnection);

        } else if (current_brand == "LS") {
            // --- 建立镭神 (LeiShen) 流水线 ---
            Ls400Parser* ls_parser = new Ls400Parser(QHostAddress(current_ip), current_port, this);
            Ls400Worker* ls_worker = new Ls400Worker(this);

            m_dispatcher->addRule(QHostAddress(current_ip), current_port, ls_parser, &Ls400Parser::inputPacket);
            connect(ls_parser, &Ls400Parser::frameReady, ls_worker, &Ls400Worker::handleFrame);

            // 镭神数据发布出口
            connect(ls_worker, &Ls400Worker::cloudReady, this, [this, i, current_ip, current_brand](const QVector<M_PointXYZI> &cloud, double ts){
                if (cloud.isEmpty()) return;

                g_total_frames_received++;

                auto lidar_frame = std::make_shared<usv::LidarFrame>();
                lidar_frame->timestamp = ts;
                lidar_frame->point_count = cloud.size();
                lidar_frame->points.reserve(cloud.size());

                for (const auto& pt : cloud) {
                    lidar_frame->points.push_back({ pt.x, pt.y, pt.z, static_cast<float>(pt.intensity) });
                }

                // 发布每一路雷达到独立 topic，供同步节点/算法使用
                std::string topicName = "topic_lidar_" + std::to_string(i);
                usv_framework::CommunicationManager::instance().getChannel<usv::LidarFrame>(topicName)->publish(lidar_frame);

                static int lidar_counts[5] = {0, 0, 0, 0, 0};
                lidar_counts[i]++;

                // 打印日志与更新画板 (回到主线程)
                QMetaObject::invokeMethod(this, [this, i, current_brand, current_ip, count=lidar_counts[i], size=cloud.size()]() {
                    if (count == 1 || count % 10 == 0) {
                        QString lidarMsg = QString("<font color='blue'>📡 [总线 %1 | 品牌:%2 | IP:%3] 封装第 %4 帧 | 点数:%5</font>")
                                            .arg(i).arg(current_brand).arg(current_ip).arg(count).arg(size);
                        ui->textBrowserLog->append(lidarMsg);
                    }
                }, Qt::QueuedConnection);

            }, Qt::QueuedConnection);
        }
    }
    // ==========================================================

    // --- 步骤 4. 启动子线程 ---
    m_pcapThread = new QThread(this);
    m_reader->moveToThread(m_pcapThread);
    m_pcapThread->start();
}

MainWindow::~MainWindow()
{
    if (m_stopFunc) m_stopFunc();

    if (m_pcapThread && m_pcapThread->isRunning()) {
        if(m_reader) m_reader->stopReading();
        m_pcapThread->quit();
        m_pcapThread->wait();
    }

    if (m_berthNode) {
        delete m_berthNode;
        m_berthNode = nullptr;
    }

    if (m_lidarSyncNode) {
        delete m_lidarSyncNode;
        m_lidarSyncNode = nullptr;
    }

    delete ui;
}

void MainWindow::onMultiLidarReady(int index, const QVector<M_PointXYZI> &cloud, double ts) { Q_UNUSED(index); Q_UNUSED(cloud); Q_UNUSED(ts); }
void MainWindow::onImageDecoded(const QImage &img, double ts) { Q_UNUSED(img); Q_UNUSED(ts); }
void MainWindow::onCloudReady(const QVector<M_PointXYZI> &cloud, double ts) { Q_UNUSED(cloud); Q_UNUSED(ts); }

// -------------------------------------------------------------
// DLL 及 UI 交互
// -------------------------------------------------------------
void MainWindow::loadAlgorithmDll()
{
    m_algoLib.setFileName("TestSubscribPublish.dll");
    if (m_algoLib.load()) {
        ui->textBrowserLog->append("<font color='green'>✅ 成功载入算法 DLL。</font>");

        auto initFunc = (void(*)())m_algoLib.resolve("initBerthDetector");
        auto processFunc = (ProcessBerthFuncDll)m_algoLib.resolve("processBerthDetector");

        if (initFunc && processFunc && m_berthNode) {
            initFunc();
            m_berthNode->setProcessFunc(processFunc);
            m_berthNode->init();
            ui->textBrowserLog->append("<font color='green'>✅ 泊位检测算法初始化完毕，并已挂载到数据总线。</font>");
        } else {
            ui->textBrowserLog->append("<font color='red'>❌ DLL 载入成功，但未找到 initBerthDetector 或 processBerthDetector 接口！</font>");
        }
    } else {
        ui->textBrowserLog->append("<font color='red'>❌ DLL 加载失败: " + m_algoLib.errorString() + "</font>");
    }
}

void MainWindow::myBerthCallback(bool is_detected, float cx, float cy, float l, float w, float angle)
{
    if (s_instance) {
        emit s_instance->berthDataReceived(is_detected, cx, cy, l, w, angle);
    }
}

void MainWindow::updateUI(bool is_detected, float cx, float cy, float l, float w, float angle)
{
    // ✨ 核心逻辑：使用静态变量或类成员来“锁定”泊位状态
    // 一旦检测到泊位，我们就在一段时间内强制显示它，不让 5 路雷达的数据把它刷掉
    static qint64 lastFoundTime = 0;

    if (is_detected) {
        // 1. 更新全局缓存的数据
        m_currentBox.isValid = true;
        m_currentBox.cx = cx;
        m_currentBox.cy = cy;
        m_currentBox.l = l;
        m_currentBox.w = w;
        m_currentBox.angle = angle;

        lastFoundTime = QDateTime::currentMSecsSinceEpoch(); // 记录最后一次看到框的时间

        // 打印日志
        QString msg = QString("<font color='magenta'><b>🎯 [DLL 触发] 发现泊位！中心:(%1, %2) 尺寸:%3x%4 角度:%5</b></font>")
                      .arg(cx).arg(cy).arg(l).arg(w).arg(angle);
        ui->textBrowserLog->append(msg);
    } else {
        // 2. 如果当前 DLL 没检测到，检查距离上次检测到是否超过了 2 秒
        // 这样可以防止 5 路雷达中有的没看到泊位导致红框消失
        qint64 currentTime = QDateTime::currentMSecsSinceEpoch();
        if (currentTime - lastFoundTime > 2000) {
            m_currentBox.isValid = false; // 超过 2 秒没看到，才真正消失
        }
    }

    // ✨ 3. 这里的 updateData 调用其实可以删掉，因为雷达的 lambda 表达式里已经在不停调用了
    // 但为了保险，留着也可以
    ui->radarView->updateDataMulti(m_pointsByLidar, m_currentBox);
}

void MainWindow::on_btnSelectFile_clicked()
{
    QString filePath = QFileDialog::getOpenFileName(static_cast<QWidget*>(this), "打开数据包", "E:/", "Pcap Files (*.pcap);;All Files (*)");
    if (!filePath.isEmpty()) {
        m_pcapFilePath = filePath;
        ui->lineEditPath->setText(m_pcapFilePath);
        ui->textBrowserLog->append("已载入路径: " + m_pcapFilePath);
    }
}

void MainWindow::on_btnStart_clicked()
{
    if (m_pcapFilePath.isEmpty()) { QMessageBox::warning(this, "提示", "请先选择文件！"); return; }
    ui->textBrowserLog->append(">>> 数据解析已启动...");

    g_total_frames_received = 0;

    QStringList files;
    files << m_pcapFilePath;
    QMetaObject::invokeMethod(m_reader, "startAnalysis", Qt::QueuedConnection, Q_ARG(QStringList, files));

    QTimer::singleShot(3000, this, [this]() {
        if (g_total_frames_received == 0) {
            ui->textBrowserLog->append("<br><font color='red'><b>⚠️ 智能诊断告警：解析启动已 3 秒，但流水线中未收到任何有效点云！</b></font>");
        } else {
            ui->textBrowserLog->append(QString("<font color='green'>✅ 智能诊断：数据流运转正常，前 3 秒共解析到 %1 帧。</font>").arg(g_total_frames_received.load()));
        }
    });
}

void MainWindow::on_btnStop_clicked()
{
    if(m_reader) m_reader->stopReading();
    ui->textBrowserLog->append(">>> 数据解析已停止。");
}

