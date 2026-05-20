#include "Ls400Worker.h"
#include <QDir>
#include <QDebug>
#include <algorithm> // 用于 std::min/max
#include <QDateTime>
Ls400Worker::Ls400Worker(QObject *parent) : QObject(parent) {
    // 1. 确保目录存在
    QDir dir;
    if (!dir.exists(m_saveDir)) {
        dir.mkpath(m_saveDir);
    }

    // 2. 初始化你的变量
    isFirst = true;
    m_fileSequence = 0;

    // initLUT(); // 如果需要初始化查找表
    //qDebug() << "Worker 初始化完成，存储路径：" << m_saveDir;
}

Ls400Worker::~Ls400Worker() {
    // 析构时强制存出最后一批数据，解决“不存储”的问题
    //flushRemainingPoints();
}

// 补全接口，防止编译报 undefined reference 错误
void Ls400Worker::processPacket(QByteArray payload) {
    Q_UNUSED(payload);
    // 这里可以放你原始包解析的逻辑
}

void Ls400Worker::handleFrame(const LidarFrame &frame) {
    if (frame.data.isEmpty()) return;
        //saveFrameToFile(frame.data, frame.timestamp);
        //m_fileSequence++;
    static int p_count = 0;
    if(++p_count % 1000 == 0){
        QDateTime dt = QDateTime::fromMSecsSinceEpoch(static_cast<qint64>(frame.timestamp * 1000));
        qDebug() << "Ls400Worker 处理帧，点数:" << frame.data.size() << " 时间戳:" <<dt.toString("yyyy-MM-dd HH:mm:ss.zzz");
    }

    emit cloudReady(frame.data,frame.timestamp);

//百万点存储
//    // 1. 累加点云到你的 m_storageBuffer
//    m_storageBuffer.append(frame.data);

//    // 2. 达到 100 万点阈值 (m_maxPointsPerFile) 触发存盘
//    if (m_storageBuffer.size() >= m_maxPointsPerFile) {
//        saveFrameToFile(m_storageBuffer, frame.timestamp);
//        m_storageBuffer.clear(); // 存完立即清空，释放内存
//        m_fileSequence++;
//    }

//    // 3. 发送显示信号（保持界面实时更新）
//    emit cloudReady(frame.data);
}

void Ls400Worker::flushRemainingPoints() {
    if (!m_storageBuffer.isEmpty()) {
        //qDebug() << ">>> 正在执行收尾存储，点数：" << m_storageBuffer.size();
        saveFrameToFile(m_storageBuffer, 0);
        m_storageBuffer.clear();
        m_fileSequence++;
    }
}

void Ls400Worker::saveFrameToFile(const QVector<M_PointXYZI> &data, double timestamp) {
    Q_UNUSED(timestamp);

    // 生成文件名，例如：LidarData/Lidar_1M_0001.las
    QString fileName = QString("%1/Lidar_%2_%3.las")
                       .arg(m_saveDir)
                       .arg(m_fileSequence, 4, 10, QChar('0'))
                       .arg(timestamp, 0, 'f', 3); // 精确到毫秒
//    QString fileName = QString("%1/Lidar_1M_%2.las")
//                       .arg(m_saveDir)
//                       .arg(m_fileSequence, 4, 10, QChar('0'));

    QFile file(fileName);
    if (!file.open(QIODevice::WriteOnly)) {
        qCritical() << "！！！无法创建文件：" << fileName << " 错误：" << file.errorString();
        return;
    }

    // A. 直接使用你在 LidarPacketStruct.h 中定义的 LASHeader
    LASHeader header;
    header.pointCount = static_cast<uint32_t>(data.size());
    header.pointsByReturn[0] = header.pointCount;

    // B. 计算 Bounding Box (让 CloudCompare 能正确显示范围)
    if (!data.isEmpty()) {
        header.minX = header.maxX = data[0].x;
        header.minY = header.maxY = data[0].y;
        header.minZ = header.maxZ = data[0].z;
        for (const auto& p : data) {
            if (p.x < header.minX) header.minX = p.x; if (p.x > header.maxX) header.maxX = p.x;
            if (p.y < header.minY) header.minY = p.y; if (p.y > header.maxY) header.maxY = p.y;
            if (p.z < header.minZ) header.minZ = p.z; if (p.z > header.maxZ) header.maxZ = p.z;
        }
    }

    // 写入 Header
    //file.write(reinterpret_cast<const char*>(&header), sizeof(LASHeader));

    // C. 批量转换点数据并分块写入 (使用你在头文件中定义的 LASPoint0)
    const int chunkSize = 100000;
    for (int i = 0; i < data.size(); i += chunkSize) {
        int count = std::min(chunkSize, (int)data.size() - i);
        QVector<LASPoint0> batch;
        batch.reserve(count);

        for (int j = 0; j < count; ++j) {
            const auto& p = data[i + j];
            LASPoint0 lp;
            // 比例缩放：LAS 通常存整型，实际值 = 存储值 * 0.001
            lp.x = static_cast<int32_t>(p.x / header.scaleX);
            lp.y = static_cast<int32_t>(p.y / header.scaleY);
            lp.z = static_cast<int32_t>(p.z / header.scaleZ);
            lp.intensity = static_cast<uint16_t>(p.intensity);
            batch.append(lp);
        }
        //写入点云数据
        //file.write(reinterpret_cast<const char*>(batch.constData()), count * sizeof(LASPoint0));
    }

    file.close();
    //qDebug() << "--- [存储成功] ---" << fileName << " 点数：" << data.size();
}

void Ls400Worker::initLUT() {
    // 你的查找表初始化逻辑
}
