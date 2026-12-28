"""Start one interactive animation render after Blender opens the exported scene."""
import os
from pathlib import Path

import bpy


def start_render():
    scene = bpy.context.scene
    movie = Path(scene.render.frame_path(frame=scene.frame_start))
    expected = Path(bpy.data.filepath).with_suffix(".mp4")
    if movie != expected or os.path.lexists(movie):
        def warning(menu, context):
            menu.layout.label(text="Check the MP4 output path before rendering.")
        bpy.context.window_manager.popup_menu(warning, title="Ozton render stopped", icon="ERROR")
        return
    bpy.ops.render.render("INVOKE_DEFAULT", animation=True)


bpy.app.timers.register(start_render)
