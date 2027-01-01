# How to use relight and depth mask

Both modules are in the darkroom. Type `relight` or `depth mask` in the module
search to find them. [FORK.md](FORK.md) says how to build this version and get
the AI model that both need.

- [Before you start: the depth map](#before-you-start-the-depth-map)
- [relight](#relight)
- [depth mask](#depth-mask)
- [If something does not work](#if-something-does-not-work)

## Before you start: the depth map

Both modules need to know how far away things in the photo are. An AI model
estimates that once per photo:

1. Open the photo in the darkroom and open one of the modules.
2. Click **analyze**. It runs in the background and can take a while.
3. When it is done, the line at the top of the module shows the size of the
   result, such as `geometry: 1024 x 683`.

The result is kept next to the photo in a `.dtdata` file. It stays valid when
you crop, rotate or correct the photo, so there is no need to analyze again.
The modules can share it: in depth mask, the button reads **use the existing
depth map** when relight already has one.

Analyzing needs the darktable preference that writes sidecar files to be
something other than "never".

## relight

Adds up to eight lights to a photo, as if they had been there when it was
taken.

### Quick start

1. Click **analyze** and wait for it to finish.
2. Lower **original light** to about 50%, so that new light shows up.
3. Click **add light**. A dot appears in the center of the image.
4. Drag the dot to where the light should be.
5. Set **color** and **intensity**.

### Moving lights on the image

| Action | What it does |
|---|---|
| click a dot | selects that light |
| drag a dot | moves the light, keeping it in front of the surface under it |
| scroll on a dot | changes its distance from the surface |
| drag a ring | points a spot or directional light at the surface there |

A dashed line joins a light to the ring it points at. The solid line on the
selected light runs from the dot to where the light really hangs.

The handles are hidden while a mask is being edited.

### View

**view** shows what the model found instead of the photo, while the module has
the focus. It does not change the export.

| Option | What it shows |
|---|---|
| image | the photo, as normal |
| normals | which way each surface faces, as colors |
| depth | near is bright, far is dark |
| valid pixels | where a surface was found. The sky is usually left out |

### Photo

These settings apply to the whole photo.

| Option | Range | What it does |
|---|---|---|
| original light | 0 to 100% | How much of the light already in the photo to keep. Lower it to let the new lights stand out. |
| specular | 0 to 100% | Strength of the shiny highlights that the new lights make. Use 0% for a matt look. |
| exposure | -3 to +3 EV | Brightness of everything that is lit. |
| shadow thickness | 0.1 to 3 | How far things are assumed to reach behind what the camera sees. Raise it when shadows have holes, lower it when thin things cast shadows that are too long. |

The sky and other places without a surface are not changed by any of these or
by the lights.

### Lights

**add light** adds a point light in the center of the image, and **remove
light** removes the selected one. **light** selects the light that the controls
below it change.

| Type | How it shines | Good for |
|---|---|---|
| point | to all sides | a lamp or a glow |
| spot | in a cone, towards its ring | picking out one thing |
| directional | in parallel, from far away | sun or moon light |
| ambient | the same everywhere | lifting or tinting the whole scene |

Only the controls that matter for the selected type are shown.

| Option | Used by | What it does |
|---|---|---|
| enabled | all | Switches the light off without losing its settings. |
| place light | all but ambient | Click it, then click the image to put the light in front of the surface there. The same as dragging the dot. |
| aim light | spot, directional | Click it, then click the image to point the light there. The same as dragging the ring. |
| color | all | Color of the light. |
| intensity | all | Brightness of the light, 0 to 20. |
| falloff | point, spot | How fast the light fades with distance. 0 means not at all, higher values keep it local. |
| inner cone | spot | Angle from the middle of the beam within which it is fully bright. |
| outer cone | spot | Angle at which the beam ends. The larger the gap to the inner cone, the softer its edge. |
| wrap | all but ambient | Lets light reach around surfaces, as from a large soft source. |
| distance from surface | all but ambient | How far the light hangs from the surface it was placed at. 1 is the median distance of the scene. |
| horizontal position | all but ambient | Higher moves the light to the right. |
| vertical position | all but ambient | Higher moves the light up. |
| position in depth | all but ambient | 0 is the camera. Lower moves the light further into the scene. |
| shadows | all but ambient | Lets things in the photo block the light. |
| shadow softness | all but ambient | How soft the edges of the shadows are. |

Placing or dragging a light sets its three positions again, so use the
position sliders last. A directional light only has a direction: moving it
changes the angle of its light, not its brightness.

### Masks

relight takes masks like most other modules. One mask limits all of its lights
together. There can only be one relight per photo.

### Tips

- For evening light, lower **original light** and add one warm directional or
  point light from the side.
- Shadows only come from things that are visible in the photo. Something
  outside the frame, or hidden behind something else, casts none.
- If a light seems to do nothing, it may be behind a hill or an object. Switch
  **shadows** off to check.

## depth mask

Makes a mask from distance, or from the sky, that other modules can use. It
does not change the photo itself.

### Quick start

This brightens only the foreground:

1. In **depth mask**, click **analyze** or **use the existing depth map**.
2. The mask shows over the image. Click **pick farthest**, then click the image
   where the mask should end.
3. Raise **far softness** until the edge is gradual enough.
4. Open the module that should use the mask, such as **exposure**, and switch
   it on.
5. In its mask controls, click the import button and choose the depth mask
   under **add raster mask**.
6. Change the exposure. Only the masked part changes.

Keep depth mask switched on, as the other module reads the mask from it.

### Options

Distances run from 0%, the nearest surface in the photo, to 100%, the
farthest. The scale gives more room to near things, so 50% is closer to you
than half of the real distance.

| Option | Default | What it does |
|---|---|---|
| show mask | on | Shows the mask over the image while the module has the focus. It does not change the export. |
| sky | leave out | **leave out** keeps the sky out of the mask, **include** adds it to the chosen distances, and **only the sky** ignores distance. |
| pick nearest | | Click it, then click the image to begin the mask at that distance. |
| pick farthest | | Click it, then click the image to end the mask at that distance. |
| nearest | 0% | Where the mask begins. |
| farthest | 50% | Where the mask ends. |
| near softness | 10% | How gradually the mask fades out towards you, before **nearest**. |
| far softness | 10% | How gradually the mask fades out into the distance, after **farthest**. |

With **only the sky**, the distance controls are hidden. Clicking the sky with
a pick button changes nothing, as it has no distance.

### Examples

| To select | nearest | farthest | sky |
|---|---|---|---|
| the foreground | 0% | pick it | leave out |
| the background | pick it | 100% | leave out |
| the background and the sky | pick it | 100% | include |
| only things at one distance | pick just in front | pick just behind | leave out |
| the sky | | | only the sky |

### Tips

- For a second mask, add another instance of depth mask. Each makes one mask.
- To select the opposite, invert the mask in the module that uses it.
- The mask can be combined with drawn shapes in that module.
- Fine things such as hair, grass and branches may not be followed exactly.

## If something does not work

| What you see | What to do |
|---|---|
| **analyze** is grayed out | Another analysis may be running, or writing sidecar files is set to "never" in the preferences. |
| analyzing fails | Check that darktable was started with AI on and with the folder that holds the model, as in [FORK.md](FORK.md#model). |
| "missing from sidecar" | The `.dtdata` file was moved or deleted, or changed by a version without these modules. Click **analyze** again. |
| no dots on the image | Open relight so that it has the focus, switch it on, analyze the photo, and stop editing any mask. |
| the depth mask is not offered | Switch depth mask on. Only modules that come later in the pipe can use it. |

These modules are experimental. Work on copies of your photos.
