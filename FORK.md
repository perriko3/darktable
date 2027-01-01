# darktable with relight and depth mask

This branch is an unofficial, experimental version of
[darktable](https://github.com/darktable-org/darktable). It is not made or
supported by the darktable project: please do not report problems with it
there. It was written with AI assistance.

It adds two modules:

- **relight** places up to eight lights in a photo: point, spot, directional
  and ambient, with shadows. They are moved with handles on the image.
- **depth mask** makes raster masks from distance or from the sky, for use in
  other modules.

Both work from a depth map of the photo that an AI model estimates once and
that is stored beside it in a `.dtdata` file.

[GUIDE.md](GUIDE.md) explains how to use them and what each option does.

## Examples

What the AI model finds in a photo: the photo, the direction of its surfaces,
and its depth.

![photo, normals and depth](.github/fork/geometry.jpg)

### relight

Lights are dots on the image that can be dragged. A spot also has a ring where
it points.

![light handles on a photo](.github/fork/handles.jpg)

The photo, a warm light behind the red bush, and a white light in a copy with
corrected perspective.

![one point light](.github/fork/point-light.jpg)

Several lights of all types, the same with corrected perspective, and a single
orange spot on the bush.

![several lights](.github/fork/lights.jpg)

The same warm light without shadows (left) and with shadows (right).

![without and with shadows](.github/fork/shadows.jpg)

Masks work as in other modules. Here a circle limits the light to the bush.

![relight with a circle mask](.github/fork/masking.jpg)

### depth mask

Exposure changed through a depth mask, strongly to make it easy to see.

![exposure changed in the foreground, the mountains and the sky](.github/fork/depth-mask.jpg)

## Build

As described in the [README](README.md#building), with AI switched on:

```bash
git clone --recurse-submodules -b relight-depthmask https://github.com/perriko3/darktable.git
cd darktable
./build.sh --prefix "$HOME/dt-relight" --build-type RelWithDebInfo --enable-ai --install
```

## Model

No model is included. The modules were made and tested with
[MoGe-3](https://github.com/microsoft/MoGe) ViT-L without its refiner. Check
the license of its weights before you use them, as it does not allow
commercial use.

[tools/ai/export_moge3.py](tools/ai/export_moge3.py) converts it. Run it in a
Python environment with MoGe installed as its README says, plus `onnx` and
`onnxruntime` (used here: Python 3.11, torch 2.6.0, onnx 1.17.0 and
onnxruntime 1.21.0). It downloads the weights from Hugging Face, and any photo
will do to check the result:

```bash
python tools/ai/export_moge3.py photo.jpg --out /path/to/models/moge3-vitl-normal
```

The inputs, outputs and folder layout that darktable expects are in
[dev-doc/AI_Tasks.md](dev-doc/AI_Tasks.md).

Start darktable with AI on and the folder that holds the model folder:

```bash
darktable --conf plugins/ai/enabled=TRUE --conf plugins/ai/models_path=/path/to/models
```

## Before you try it

- Use a separate settings folder (`--configdir`) and copies of your photos.
- Official darktable cannot show edits made with these modules.
- Do not open the same photo in a version without them: it can delete the
  depth map from the `.dtdata` file.
- Only tested on Debian 13 with an NVIDIA graphics card.
