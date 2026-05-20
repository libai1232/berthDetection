#include "RadarViewWidget.h"
#include <QtMath>
#include <QDateTime> // 必须包含此头文件

RadarViewWidget::RadarViewWidget(QWidget *parent)
    : QWidget(parent), m_scale(10.0f) // ✨ 1. 缩放比例从30降到10，确保能看到20米外的物体
{
    QPalette pal = palette();
    pal.setColor(QPalette::Window, Qt::black);
    setAutoFillBackground(true);
    setPalette(pal);

    m_box.isValid = false;
    m_lastValidTime = 0;
}

void RadarViewWidget::updateData(const QVector<QPointF>& points, const BerthBox& box)
{
    m_use_multi_points = false;
    m_points = points;

    // ✨ 2. 解决闪烁的核心逻辑：持久化（Latch）
    if (box.isValid) {
        // 如果当前雷达看到了泊位，更新数据并刷新时间
        m_box = box;
        m_lastValidTime = QDateTime::currentMSecsSinceEpoch();
    } else {
        // 如果当前雷达没看到，检查“上一帧”看到的时间
        // 如果在 1000 毫秒（1秒）内检测到过，就继续显示旧的框，不让它消失
        qint64 currentTime = QDateTime::currentMSecsSinceEpoch();
        if (currentTime - m_lastValidTime > 1000) {
            m_box.isValid = false;
        }
    }

    update(); // 触发重绘
}

void RadarViewWidget::updateDataMulti(const std::array<QVector<QPointF>, 5>& points_by_lidar, const BerthBox& box)
{
    m_use_multi_points = true;
    m_points_by_lidar = points_by_lidar;

    if (box.isValid) {
        m_box = box;
        m_lastValidTime = QDateTime::currentMSecsSinceEpoch();
    } else {
        qint64 currentTime = QDateTime::currentMSecsSinceEpoch();
        if (currentTime - m_lastValidTime > 1000) {
            m_box.isValid = false;
        }
    }

    update();
}

void RadarViewWidget::paintEvent(QPaintEvent *event)
{
    Q_UNUSED(event);
    QPainter painter(this);
    painter.setRenderHint(QPainter::Antialiasing);

    // --- 1. 建立坐标系 ---
    int originX = width() / 2;
    int originY = height() - 80; // 原点设在底部向上一点

    // 画坐标辅助线
    painter.setPen(QPen(Qt::darkGray, 1, Qt::DashLine));
    painter.drawLine(originX, 0, originX, height());
    painter.drawLine(0, originY, width(), originY);

    // --- 2. 绘制绿色点云 ---
    if (m_use_multi_points) {
        const QColor colors[5] = {
            QColor(0, 255, 0),
            QColor(0, 255, 255),
            QColor(255, 255, 0),
            QColor(255, 0, 255),
            QColor(255, 255, 255),
        };
        for (int i = 0; i < 5; ++i) {
            painter.setPen(QPen(colors[i], 1));
            for (const auto& pt : qAsConst(m_points_by_lidar[i])) {
                float screenX = originX - pt.y() * m_scale;
                float screenY = originY - pt.x() * m_scale;
                painter.drawPoint(screenX, screenY);
            }
        }
    } else {
        painter.setPen(Qt::green);
        for (const auto& pt : qAsConst(m_points)) {
            float screenX = originX - pt.y() * m_scale;
            float screenY = originY - pt.x() * m_scale;
            painter.drawPoint(screenX, screenY);
        }
    }

    // --- 3. 绘制红色泊位框 ---
    if (m_box.isValid) {
        painter.save();

        // 坐标转换
        // 根据日志 cy=21, cx=11，比例10
        // boxScreenX = originX - 210 (会在屏幕左侧出现)
        float boxScreenX = originX - m_box.cy * m_scale;
        float boxScreenY = originY - m_box.cx * m_scale;

        painter.translate(boxScreenX, boxScreenY);

        // ✨ 3. 修正角度：日志是 66.37，直接旋转即可
        painter.rotate(-m_box.angle);

        float rectW = m_box.w * m_scale;
        float rectL = m_box.l * m_scale;

        // 样式设置：增加线宽，让它更明显
        painter.setPen(QPen(Qt::red, 3));
        painter.setBrush(QColor(255, 0, 0, 80)); // 半透明红

        // 绘制矩形 (中心对齐)
        painter.drawRect(QRectF(-rectW / 2.0, -rectL / 2.0, rectW, rectL));

        // 调试：在中心画个醒目的黄点，确认位置
        painter.setPen(Qt::yellow);
        painter.drawPoint(0, 0);

        painter.restore();
    }
}
