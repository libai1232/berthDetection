#include "pcapngreader.h"
#include <pcap.h>
#include <QDebug>
#include <QElapsedTimer>
#include <QThread>
#include <QtEndian>

PcapngReader::PcapngReader(QObject *parent) : QObject(parent), m_handle(nullptr) {}

PcapngReader::~PcapngReader() {
    if (m_handle) pcap_close(m_handle);
}

void PcapngReader::startAnalysis(const QStringList &files) {

    m_stopRequested = false; // 1. 必须重置停止标志

    for (const QString &file : files) {
        if (m_stopRequested) break;

        // 2. 确保 open 内部每次都会 pcap_open_offline
        if (this->open(file)) {
            this->readLoop();
            // 3. 读完必须关闭句柄，否则下次 open 同一个文件或频繁切换会报错
            this->close();
        }
    }
    emit finished();
}

bool PcapngReader::open(const QString &file) {
    char errbuf[PCAP_ERRBUF_SIZE];
    QByteArray ba = file.toLocal8Bit();
    m_handle = pcap_open_offline(ba.data(), errbuf);
    return m_handle != nullptr;
}

void PcapngReader::close() {
    if (m_handle) {
        pcap_close(m_handle);
        m_handle = nullptr; // 必须置空！
    }
}



void PcapngReader::readLoop() {
    if (!m_handle) return;

    struct pcap_pkthdr* header;
    const u_char* data;
    QElapsedTimer wallClock;
    double firstPacketTime = -1.0;
    int res;

    static int debugCount = 0;
    if (++debugCount % 500 == 0) { // 每500个包才发一次信号，看看界面还卡不卡

    }

    // 核心循环：只要没请求停止且能读到数据包就继续
    while (!m_stopRequested && (res = pcap_next_ex(m_handle, &header, &data)) >= 0) {
        if (res == 0) continue;

        // --- 1. 控速同步 ---
        double currentPacketTime = header->ts.tv_sec + (header->ts.tv_usec / 1000000.0);
        if (firstPacketTime < 0) {
            firstPacketTime = currentPacketTime;
            wallClock.start();
            //以后要删除
            //QThread::msleep(50); // 给驱动 50ms 时间完成 init 和 start
        } else {
            double targetElapsedMs = (currentPacketTime - firstPacketTime) * 1000.0;
            qint64 elapsed = wallClock.elapsed();
            if (targetElapsedMs > elapsed) {
                QThread::msleep(static_cast<unsigned long>(targetElapsedMs - elapsed));
            }
        }

        // --- 2. 协议解析 (增加安全加固) ---
        if (header->caplen < 42) continue;
        const u_char* ip = data + 14;
        if (((ip[0] >> 4) & 0x0F) != 4) continue;

        quint8 ihl = (ip[0] & 0x0F) * 4;
        if (header->caplen < (uint)(14 + ihl + 8)) continue; // 防止畸形包越界

        const u_char* udp = ip + ihl;
        quint16 srcPort = qFromBigEndian<quint16>(*(const quint16*)(udp));

        // 【关键修复】：使用 memcpy 替代 reinterpret_cast
        // 这样可以防止在 64 位系统上因为地址没对齐导致的 Crash
        quint32 ipAddr;
        memcpy(&ipAddr, ip + 12, 4);
        QHostAddress srcIp(qFromBigEndian(ipAddr));

        int payloadLen = header->caplen - (14 + ihl + 8);
        if (payloadLen > 0) {
            // 正常发送数据
            emit udpPacket(srcIp, srcPort, QByteArray((const char*)(udp + 8), payloadLen), currentPacketTime);
        }
    }

    // --- 【修改点】：删掉了 pcap_close(m_handle) 和 m_handle = nullptr ---
    // 任务交给外层的 startAnalysis 统一调用 this->close() 处理
    qDebug() << "子线程 readLoop 迭代结束，等待外层关闭句柄。";
}
