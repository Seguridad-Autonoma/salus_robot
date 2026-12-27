"""Validate the real launch combination before starting any children."""


def validate_real_dispatch(context):
    args = context.launch_configurations
    if args["real_hybrid_dispatch"] == "true" and (
        args["real_rolling_horizon"] != "true" or args["experimental_collision_hold"] != "true"
    ):
        raise RuntimeError("real_hybrid_dispatch requires real_rolling_horizon and experimental_collision_hold")
