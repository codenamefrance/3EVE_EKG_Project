
#include <cstdio>
#include <cstring>

#include "edge-impulse-sdk/classifier/ei_run_classifier.h"

// Temporary zero-filled input for the first smoke test.
// Replace with an actual ECG window after compilation works.
static const float ecg_window[EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE] = {0.0f};

static int get_signal_data(
    size_t offset,
    size_t length,
    float *out_ptr
) {
    if (offset > EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE ||
        length > EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE - offset) {
        return -1;
    }

    memcpy(
        out_ptr,
        ecg_window + offset,
        length * sizeof(float)
    );

    return 0;
}

extern "C" void app_main(void)
{
    printf("Edge Impulse ECG test on ESP32-C6\n");
    printf("Input frame size: %d\n",
           EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE);

    signal_t signal = {};
    signal.total_length = EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE;
    signal.get_data = get_signal_data;

    ei_impulse_result_t result = {};

    EI_IMPULSE_ERROR err =
        run_classifier(&signal, &result, false);

    if (err != EI_IMPULSE_OK) {
        printf("Inference failed: %d\n", err);
        return;
    }

    printf("DSP: %d ms\n", result.timing.dsp);
    printf("Inference: %d ms\n",
           result.timing.classification);

    printf("Classification results:\n");

    for (size_t i = 0; i < EI_CLASSIFIER_LABEL_COUNT; i++) {
        printf("%s: %.5f\n",
               result.classification[i].label,
               result.classification[i].value);
    }

#if EI_CLASSIFIER_HAS_ANOMALY == 1
    printf("Anomaly score: %.5f\n", result.anomaly);
#endif
}
