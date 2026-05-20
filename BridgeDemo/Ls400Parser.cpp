#include "Ls400Parser.h"
#include <QDebug>

Ls400Parser::Ls400Parser(const QHostAddress &ip, quint16 port, QObject *parent)
    : QObject(parent), m_ip(ip), m_port(port)
{
    qRegisterMetaType<std::shared_ptr<TimedFrame<QVector<M_PointXYZI>>>>("std::shared_ptr<TimedFrame<QVector<M_PointXYZI>>>");

    // 信号改为
    // void frameReady(std::shared_ptr<TimedFrame<QVector<M_PointXYZI>>> frame);
    // 1. 初始化 SDK 驱动
    m_sdkDriver = std::make_shared<GetLidarData_LS>();

    // 2. 模仿学习代码中的回调机制，但对接 Qt 信号
    m_sdkCallback = [this](std::shared_ptr<std::vector<MuchLidarData>> points, int flag, std::string info) {
        this->handleSdkData(points);
    };

    m_sdkDriver->setCallbackFunction(&m_sdkCallback);

    // 启动离线/实时解析模式
    m_sdkDriver->LidarOfflineDataStar();
}

Ls400Parser::~Ls400Parser() {
    if (m_sdkDriver) m_sdkDriver->LidarStop();
}

void Ls400Parser::inputPacket(const QByteArray& packet, double timestamp) {
    if (!isFirst) {
        qDebug() << "Ls400Parser: 开始接收数据流，源 IP:" << m_ip.toString();
        isFirst = true;
    }

    // 暂存当前包的时间戳，SDK 回调时会用到
    m_currentTimestamp = timestamp;

    // 3. 将原始字节流送入 SDK（模仿 CollectionDataArrive）
    // 注意：这里传入的是你已经在外部过滤好的干净数据
    m_sdkDriver->CollectionDataArrive((void*)packet.constData(), (uint16_t)packet.size());
}

void Ls400Parser::handleSdkData(std::shared_ptr<std::vector<MuchLidarData>> points) {
    if (!points || points->empty()) return;

    // 4. 构建输出帧
    TimedFrame<QVector<M_PointXYZI>> frame;
    frame.timestamp = m_currentTimestamp; // 使用 inputPacket 传入的时间轴同步

    frame.data.reserve(points->size());

    // 5. 模仿学习代码中的坐标转换逻辑
    for (const auto& p : *points) {
        M_PointXYZI pt;
        pt.x = p.X;
        pt.y = p.Y;
        pt.z = p.Z;
        pt.intensity = static_cast<float>(p.Intensity);
        frame.data.append(pt);
    }

    // 6. 发射信号（对外接口完全兼容）
    emit frameReady(frame);
}
