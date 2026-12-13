#!/usr/bin/env bash
# Downloads the YuNet face detector and SFace recognizer ONNX models into
# the current directory (run this from manibot_vision/scripts/).
set -e

DET_NAME="face_detection_yunet_2023mar.onnx"
REC_NAME="face_recognition_sface_2021dec.onnx"

DET_URL_PRIMARY="https://raw.githubusercontent.com/opencv/opencv_zoo/main/models/face_detection_yunet/${DET_NAME}"
REC_URL_PRIMARY="https://raw.githubusercontent.com/opencv/opencv_zoo/main/models/face_recognition_sface/${REC_NAME}"

DET_URL_FALLBACK="https://huggingface.co/opencv/opencv_zoo/resolve/main/models/face_detection_yunet/${DET_NAME}"
REC_URL_FALLBACK="https://huggingface.co/opencv/opencv_zoo/resolve/main/models/face_recognition_sface/${REC_NAME}"

download() {
  local out="$1" primary="$2" fallback="$3"
  echo "Downloading ${out} ..."
  curl -L --fail -o "${out}" "${primary}" || true
  # A real ONNX file is at least ~100 KB. If it's tiny, we likely got an
  # LFS pointer stub instead of the binary -> retry with the HF mirror.
  if [ ! -s "${out}" ] || [ "$(stat -c%s "${out}" 2>/dev/null || stat -f%z "${out}")" -lt 100000 ]; then
    echo "  primary source looked wrong, retrying with fallback mirror..."
    curl -L --fail -o "${out}" "${fallback}"
  fi
  echo "  OK: ${out} ($(du -h "${out}" | cut -f1))"
}

download "${DET_NAME}" "${DET_URL_PRIMARY}" "${DET_URL_FALLBACK}"
download "${REC_NAME}" "${REC_URL_PRIMARY}" "${REC_URL_FALLBACK}"

echo "Done. Both models are in $(pwd)."
