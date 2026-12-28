"""Validate the real launch combination before starting any children."""


def validate_real_dispatch(context):
    args = context.launch_configurations
    for option in ("real_hybrid_dispatch", "experimental_path_brake"):
        if args.get(option) == "true" and (
            args["real_rolling_horizon"] != "true" or args["experimental_collision_hold"] != "true"
        ):
            raise RuntimeError(
                f"{option} requires real_rolling_horizon and experimental_collision_hold")
