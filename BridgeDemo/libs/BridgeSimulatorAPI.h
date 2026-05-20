#pragma once

#define BRIDGE_API __declspec(dllexport)

// =========================================================================
// 基础数据结构定义 (供输入使用)
// =========================================================================
struct C_LidarPoint {
    float x; float y; float z; float intensity;
};

// =========================================================================
// 输出结果定义 (对应三位同学的文档)
// =========================================================================

// 1. 桥梁检测结果 (王敦鸣)
struct C_BridgeImageResult {
    bool is_detected;
    float confidence;
    // 因为 C 接口不能传 cv::Mat，我们让 DLL 把画好框的图像数据以指针形式传回来
    unsigned char* rendered_img_data;
    int img_width;
    int img_height;
};

// 2. 泊位检测结果 (杜承志)
struct C_BerthResult {
    bool is_detected;
    float cx;       // 泊位中心在雷达/车体坐标系下的左右位置
    float cy;       // 泊位中心在雷达/车体坐标系下的前后距离
    float w;        // 泊位开口方向的尺寸
    float l;        // 泊位深度的尺寸
    float angle;    // 泊位相对于基准轴的旋转偏角（弧度或角度）
};

// 3. 桥洞 3D 检测结果 (杨昊)
struct C_BridgeHoleResult {
    // 1. 检测状态
    bool is_detected;   // 是否成功检测到满足通航条件的桥洞 (true: 已检测到, false: 未检测到)

    // 2. 桥洞三维物理中心点坐标 (3D Center Position)
    float x;            // 横向坐标：桥洞中心点在水平面左右方向的位置
    float y;            // 垂向坐标：桥洞中心点在垂直方向的位置 (相对雷达的高度)
    float z;            // 纵向坐标：桥洞中心点距离雷达/船体的纵向深度 (远近)

    // 3. 桥洞安全通航尺寸 (Physical Dimensions)
    float width;        // 通航宽度：桥洞左右两侧障碍物之间的实际物理跨度
    float height;       // 净空高度：从当前动态水面到桥梁底部的最高安全通航高度
};

extern "C" {
    // =====================================================================
    // 王敦鸣
    // =====================================================================
    // 初始化模型 (传入模型路径和阈值)
    BRIDGE_API bool initImageBridgeDetector(const char* model_path, float conf_threshold);

    // 处理单帧图像
    BRIDGE_API void processImageBridgeDetector(
        unsigned char* img_data, int width, int height,
        C_BridgeImageResult* out_result
    );


    // =====================================================================
    // 杜承志
    // =====================================================================
    BRIDGE_API void initBerthDetector();

    // 假设泊位检测依赖雷达 (如果他需要图像，就加上图像参数)
    BRIDGE_API void processBerthDetector(
        C_LidarPoint* points, int point_count,
        C_BerthResult* out_result
    );


    // =====================================================================
    // 杨昊
    // =====================================================================
    BRIDGE_API void initBridgeHoleDetector();

    BRIDGE_API void processBridgeHoleDetector(
        double timestamp,
        C_LidarPoint* points, int point_count,
        unsigned char* img_data, int img_width, int img_height,
        C_BridgeHoleResult* out_result
    );
}