#ifndef PCAPNGREADER_H
#define PCAPNGREADER_H

#include <QObject>
#include <QHostAddress>
#include <QStringList>
#include <atomic>

// 前置声明，无需在头文件包含 pcap.h
struct pcap;
typedef struct pcap pcap_t;

class PcapngReader : public QObject {
    Q_OBJECT
public:
    explicit PcapngReader(QObject *parent = nullptr);
    ~PcapngReader();

    // 核心控制
    void stopReading() { m_stopRequested = true; }
    bool isStopRequested() const { return m_stopRequested.load(); }

public slots:
    // 外部调用此槽函数开始批量任务
    void startAnalysis(const QStringList &files);

signals:
    void udpPacket(QHostAddress ip, quint16 port, QByteArray payload, double timestamp);
    void finished(); // 整个列表处理完或停止时发射

private:
    bool open(const QString &file);
    void close();
    void readLoop(); // 内部封装具体的 while 循环

    pcap_t* m_handle = nullptr;
    std::atomic<bool> m_stopRequested{false};
};

#endif
