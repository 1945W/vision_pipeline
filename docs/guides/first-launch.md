# First Launch Checklist

1. Choose DML for DirectML/ONNX, or CUDA for a supported NVIDIA GPU with CUDA/TensorRT installed.
2. Put a compatible detector model in `models` beside `ai.exe`. The DML build artifact does not include a detector model. DML uses `.onnx`; CUDA loads `.engine` or generates it from ONNX.
3. Start the app to create `config.ini` and the default graphs.
4. Open the menu with Home and edit node settings; changes save automatically.
5. Select the capture source and `input_method` for your setup. A fresh configuration defaults to a virtual camera and MAKCU, which require matching devices.

See [backends](backends.md), [node graphs](node-graphs.md), [configuration](../config.md) and [building](../build.md).
