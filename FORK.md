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

## Build

As described in the [README](README.md#building), with AI switched on:

```bash
git clone --recurse-submodules -b relight-depthmask https://github.com/perriko3/darktable.git
cd darktable
./build.sh --prefix "$HOME/dt-relight" --build-type RelWithDebInfo --enable-ai --install
```

## Model

No model is included. The modules were made and tested with
[MoGe-3](https://github.com/microsoft/MoGe) ViT-L without its refiner,
exported to ONNX. Check the license of its weights before you use them, as it
does not allow commercial use. The inputs, outputs and folder layout that
darktable expects are in [dev-doc/AI_Tasks.md](dev-doc/AI_Tasks.md).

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
