"""In-app dispatch panel for one Isaac session."""
import math

from scripts.mission_gui import COORDS, plan, INVENTORY
from aerox_core.models.config import DEFAULT


def wait_for_mission(app, args, scene):
    import omni.ui as ui
    import omni.usd
    from isaacsim.core.utils.viewports import set_camera_view

    preview = scene(app, False, tuple(COORDS), True, preview=True)
    app.update()
    set_camera_view(eye=[1.1, -1.7, .95], target=[0, 0, .08])
    window = ui.Window("AEROX  |  Dispatch", width=390, height=325)
    ready = False

    def submit():
        nonlocal ready
        try:
            stops = plan(task.as_string)
            dims = tuple(field.as_float for field in fields) if len(stops) == 2 else (20.,10.,5.)
            if not all(1 <= d <= 100 for d in dims):
                raise ValueError("Enter dimensions from 1 to 100 cm.")
            mass = math.prod(dims) / 4000
            if mass > DEFAULT.max_payload_kg:
                raise ValueError(f"Too heavy ({mass:.3f} kg). Limit {DEFAULT.max_payload_kg} kg.")
            args.route = tuple(COORDS[i] for i in stops)
            args.package_cm = dims
            args.payload = mass
            args.inventory = True
            ready = True
        except ValueError as exc:
            status.text = str(exc)

    with window.frame:
        with ui.VStack(spacing=7):
            ui.Label("Docked at A    |    Delivery pads B to H")
            task = ui.StringField().model
            task.set_value("Pick up at A, deliver to D, return home")
            ui.Label(INVENTORY, word_wrap=True)
            ui.Label("A only · Length, width and height in cm")
            fields = []
            with ui.HStack(spacing=6):
                for value in args.package_cm:
                    model = ui.FloatField().model
                    model.set_value(value)
                    fields.append(model)
            status = ui.Label("", word_wrap=True)
            def estimate(*_):
                mass = math.prod(field.as_float for field in fields) / 4000
                status.text = f"A only · {mass:.3f} kg at 250 kg/m³. Automatic return to A."
            for field in fields:
                field.add_value_changed_fn(estimate)
            estimate()
            ui.Button("Launch mission", clicked_fn=submit, height=36)

    while app.is_running() and window.visible and not ready:
        app.update()
    window.visible = False
    if not ready or not app.is_running():
        return False
    # Discard preview transforms before authoring the selected route.
    omni.usd.get_context().new_stage()
    app.update()
    return True
