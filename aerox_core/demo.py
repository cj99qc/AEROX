"""Run an energy estimate from either a checkout or an installed wheel."""
from .models import load_config, EnergyModel


def main() -> None:
    model = EnergyModel.from_config(load_config())
    estimate = model.budget(payload_kg=0.5, distance_m=500.0)
    print(f"SIMULATION RESULTS: 1 km round trip energy budget={estimate.total_wh:.2f} Wh, "
          f"feasible={estimate.feasible}")


if __name__ == "__main__":
    main()
