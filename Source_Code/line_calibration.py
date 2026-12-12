# Lab 0x06: JSON storage used at startup, before the scheduler starts.
# Motors remain disabled during calibration. Startup code handles file errors.
# calibration is a dictionary with three lists or tuples of length 13:
#   "channels": printed sensor numbers in driver order (not MCU pin names).
#   "black": measured average ADC counts on black, in that same order.
#   "white": measured average ADC counts on white, in that same order.
# Store ADC counts (0-4095), not normalized weights. Convert ulab arrays to
# ordinary lists with .tolist() before storing them. JSON loads arrays as lists.

import json


def validate_calibration(calibration, channels, min_span, adc_max=4095):
    white, black = calibration["white"], calibration["black"]
    if len(channels) != 13 or list(calibration["channels"]) != list(channels):
        raise ValueError("Calibration must match all 13 configured channels")
    if len(white) != 13 or len(black) != 13 or not 0 < min_span <= adc_max:
        raise ValueError("Invalid calibration lengths or minimum span")
    for w, b in zip(white, black):
        if not 0 <= w < b <= adc_max or b - w < min_span:
            raise ValueError("Invalid black/white values or insufficient contrast")
    return calibration


def save_calibration(filename, calibration, channels, min_span, adc_max=4095):
    # Validate before opening the destination, then write the JSON file.
    validate_calibration(calibration, channels, min_span, adc_max)
    with open(filename, "w") as file:
        json.dump(calibration, file)


def load_calibration(filename, channels, min_span, adc_max=4095):
    # Read and validate; startup code reports errors or repeats calibration.
    with open(filename, "r") as file:
        calibration = json.load(file)
    validate_calibration(calibration, channels, min_span, adc_max)
    return calibration
def compute_centroid(calibration, adc_values):
    y_hat = 0
    channels = calibration["channels"]
    W = calibration["white"]
    B = calibration["black"]
    q = [0] * len(channels)
    w = [0] * len(channels)
    y_w = 0
    y = [24 - i * 4 for i in range(13)]
    for i,ai in enumerate(adc_values):
        q[i] = (ai - W[i])/(B[i]-W[i])
        w[i] = min(max(q[i],0),1) # Compute weights
        y_w += y[i]*w[i]
        if sum(w) == 0: # Check if weights sum to zero
            y_hat = 0
        else: # Compute centroid
            y_hat = y_w/sum(w)
    return y_hat # return centroid

# Usage in your startup code, AFTER measuring all channels on black, then white:
# from line_calibration import save_calibration, load_calibration
# channels = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13]
# Reorder channels if your driver reads them in a different order.
# black_averages and white_averages each contain 13 measured numbers, ordered
# exactly like channels; they come from your captures, not from this helper.
# calibration = {
#     "channels": channels,
#     "black": list(black_averages),
#     "white": list(white_averages),
# }
# min_span = 10  # Example ADC-count threshold; choose for your contrast/noise.
# save_calibration("line_calibration.json", calibration, channels, min_span)
# At a later startup, reuse the file only if sensing conditions are unchanged:
# calibration = load_calibration("line_calibration.json", channels, min_span)
# white = calibration["white"]  # white[i] belongs to channels[i].
# black = calibration["black"]  # black[i] belongs to that same channels[i].
