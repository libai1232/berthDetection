#ifndef RADARVIEWWIDGET_H
#define RADARVIEWWIDGET_H

#include <QWidget>
#include <QPainter>
#include <QVector>
#include <QPointF>
#include <array>

// 定义泊位框的数据结构
struct BerthBox {
    float cx = 0.0f;
    float cy = 0.0f;
    float l = 0.0f;
    float w = 0.0f;
    float angle = 0.0f; // 弧度
    bool isValid = false; // 是否检测到
};

class RadarViewWidget : public QWidget
{
    Q_OBJECT
public:
    explicit RadarViewWidget(QWidget *parent = nullptr);

    // 提供给外部更新数据的接口
    void updateData(const QVector<QPointF>& points, const BerthBox& box);
    void updateDataMulti(const std::array<QVector<QPointF>, 5>& points_by_lidar, const BerthBox& box);

protected:
    // Qt 核心绘图事件
    void paintEvent(QPaintEvent *event) override;

private:
    std::array<QVector<QPointF>, 5> m_points_by_lidar{};
    bool m_use_multi_points = false;
    QVector<QPointF> m_points; // 点云数据 (保存的是实际物理坐标，单位：米)
    BerthBox m_box;            // 泊位框数据
    float m_scale;             // 缩放比例：1米对应多少像素
    qint64 m_lastValidTime;
};

#endif // RADARVIEWWIDGET_H
