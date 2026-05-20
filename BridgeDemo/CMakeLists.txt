cmake_minimum_required(VERSION 3.12)
project(BridgeDemo LANGUAGES CXX)

# --- 1. 全局设置 ---
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_AUTOUIC ON)
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)

# --- 2. 自动化路径定义 (基于项目根目录) [cite: 8] ---
set(EXTERNAL_DIR "${CMAKE_CURRENT_SOURCE_DIR}/external")
set(FFMPEG_ROOT  "${EXTERNAL_DIR}/ffmpeg/ffmpeg-master-latest-win64-gpl-shared")
set(NPCAP_ROOT   "${EXTERNAL_DIR}/Npcap_SDK")
set(OPENCV_ROOT  "${EXTERNAL_DIR}/opencv/opencv/build")
set(EIGEN_ROOT   "${EXTERNAL_DIR}/Eigen3")
set(LOCAL_LIB_DIR "${CMAKE_CURRENT_SOURCE_DIR}/lib")

# --- 3. 查找 Qt5 组件 ---
find_package(Qt5 COMPONENTS Widgets Network REQUIRED)

# --- 4. 定义程序源文件 ---
add_executable(${PROJECT_NAME} WIN32
    main.cpp
    mainwindow.cpp
    mainwindow.h
    mainwindow.ui


    # ✨ 把你刚刚建的两个文件名加在这里！
    RadarViewWidget.cpp
    RadarViewWidget.h

    BridgeDetectionNode.h
    Decoder.h

    SensorSyncNode.h

    # 基础组件
    CommunicationManager.h
    threadsafequeue.h
    common_types.h
    BaseWorker.h
    BaseWorker.cpp

    # 雷达解析流水线 (核心任务)
    PcapngReader.cpp    PcapngReader.h
    UdpDispatcher.cpp   UdpDispatcher.h
    Ls400Parser.cpp     Ls400Parser.h
    Ls400Worker.cpp     Ls400Worker.h
    LidarPacketStruct.h
    RsLidarParser.cpp   RsLidarParser.h
    RsLidarWorker.cpp   RsLidarWorker.h
    # 视频/解码组件
    RtpParserH264.cpp   RtpParserH264.h
    VideoWorker.cpp     VideoWorker.h
    ffmpeg_wrapper.cpp  ffmpeg_wrapper.h
    AVDecoder.cpp       AVDecoder.h
    h265decoder.cpp     h265decoder.h

)

# --- 5. 头文件包含路径 [cite: 6] ---
target_include_directories(${PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/libs
    "${CMAKE_CURRENT_SOURCE_DIR}"
    "${CMAKE_CURRENT_SOURCE_DIR}/rs_driver"
    "${CMAKE_CURRENT_SOURCE_DIR}/rs_driver/src"
    "${FFMPEG_ROOT}/include"
    "${NPCAP_ROOT}/Include"
    "${OPENCV_ROOT}/include"
    "${EIGEN_ROOT}/include"
)

# --- 6. 链接库文件 [cite: 7] ---
target_link_libraries(${PROJECT_NAME} PRIVATE
    Qt5::Widgets
    Qt5::Network

    # 雷达与网络依赖
    "${LOCAL_LIB_DIR}/libGetLidarData_LS.dll.a"
    "${LOCAL_LIB_DIR}/libwpcap.a"
    "${LOCAL_LIB_DIR}/libPacket.a"
    ws2_32

    # FFmpeg 依赖
    "${LOCAL_LIB_DIR}/libavcodec.dll.a"
    "${LOCAL_LIB_DIR}/libavformat.dll.a"
    "${LOCAL_LIB_DIR}/libswscale.dll.a"
    "${LOCAL_LIB_DIR}/libavutil.dll.a"

    # ✨ 暂时注释掉 OpenCV 链接，解决 MinGW 不兼容 VC 库的问题
    # "${OPENCV_ROOT}/x64/vc15/lib/opencv_world460.lib"
)

# --- 7. 自动拷贝运行环境 (可选) [cite: 8] ---
if(WIN32)
    add_custom_command(TARGET ${PROJECT_NAME} POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_directory
        "${FFMPEG_ROOT}/bin"
        "$<TARGET_FILE_DIR:${PROJECT_NAME}>"
        COMMENT "正在拷贝 FFmpeg 运行库..."
    )
endif()
