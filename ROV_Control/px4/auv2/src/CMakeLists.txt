# 作为 PX4 外部目录加载。只追加 msg/dds_topics.yaml，不编入额外飞控模块。
# 在不支持附加表的源码上显式停止，防止构建成功但漏掉压力。
if(NOT COMMAND px4_get_dds_topics_files)
  if(NOT EXISTS "${PX4_SOURCE_DIR}/cmake/px4_dds_topics.cmake")
    message(FATAL_ERROR "The AUV2 overlay requires PX4 DDS topic list merging (tested on 672f8660e0)")
  endif()
endif()
