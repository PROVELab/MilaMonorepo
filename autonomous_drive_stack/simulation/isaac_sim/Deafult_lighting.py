import omni.kit.actions.core

registry = omni.kit.actions.core.get_action_registry()

registry.get_action(
    "omni.kit.viewport.menubar.lighting",
    "set_lighting_mode_rig"
).execute(lighting_mode="Default")


