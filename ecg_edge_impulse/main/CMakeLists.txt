
set(MODEL_FOLDER "${CMAKE_CURRENT_LIST_DIR}/..")
set(EI_SDK_FOLDER "${MODEL_FOLDER}/edge-impulse-sdk")

include("${EI_SDK_FOLDER}/cmake/utils.cmake")

RECURSIVE_FIND_FILE_EXCLUDE_DIR(
    EI_CPP_FILES "${EI_SDK_FOLDER}" "CMSIS" "*.cpp"
)

RECURSIVE_FIND_FILE_EXCLUDE_DIR(
    EI_CC_FILES "${EI_SDK_FOLDER}" "CMSIS" "*.cc"
)

RECURSIVE_FIND_FILE_EXCLUDE_DIR(
    EI_C_FILES "${EI_SDK_FOLDER}" "CMSIS" "*.c"
)

RECURSIVE_FIND_FILE_EXCLUDE_DIR(
    MODEL_CPP_FILES "${MODEL_FOLDER}/tflite-model" "CMSIS" "*.cpp"
)

RECURSIVE_FIND_FILE_EXCLUDE_DIR(
    MODEL_CC_FILES "${MODEL_FOLDER}/tflite-model" "CMSIS" "*.cc"
)

idf_component_register(
    SRCS
        "main.cpp"
        ${EI_CPP_FILES}
        ${EI_CC_FILES}
        ${EI_C_FILES}
        ${MODEL_CPP_FILES}
        ${MODEL_CC_FILES}
    INCLUDE_DIRS
        "${MODEL_FOLDER}"
        "${MODEL_FOLDER}/model-parameters"
        "${MODEL_FOLDER}/tflite-model"
        "${EI_SDK_FOLDER}"
        "${EI_SDK_FOLDER}/porting/espressif/esp-dsp/modules/fft/include"
        "${EI_SDK_FOLDER}/porting/espressif/esp-dsp/modules/common/include"
)
