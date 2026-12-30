"""Transparent scenario economics. Every monetary value is caller supplied.

The model is an accounting calculator, not a market estimate. Inputs and
outputs carry explicit simulation/design-assumption labels; no prices,
utilization, success rates, or discount rates are embedded as defaults.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Mapping

LABEL = "SIMULATION RESULTS"
ALTERNATIVE_LABEL = "FICTIONAL ALTERNATIVE SCENARIO"


def _number(name: str, value: float, *, minimum: float = 0.0) -> None:
    if type(value) not in (int, float) or not math.isfinite(value) or value < minimum:
        raise ValueError(f"{name} must be finite and >= {minimum}")


def _items(name: str, values: Mapping[str, float]) -> tuple[tuple[str, float], ...]:
    if not isinstance(values, Mapping):
        raise ValueError(f"{name} must be a mapping of named values")
    result = []
    for key, value in values.items():
        if not isinstance(key, str) or not key.strip():
            raise ValueError(f"{name} keys must be non-empty strings")
        _number(f"{name}[{key}]", value)
        result.append((key, float(value)))
    return tuple(sorted(result))


@dataclass(frozen=True)
class Alternative:
    """Caller-defined comparison; the name is explicitly treated as fictional."""

    name: str
    cost_per_attempt: float
    cost_per_km: float

    def __post_init__(self) -> None:
        if not isinstance(self.name, str) or not self.name.strip():
            raise ValueError("alternative name must be a non-empty string")
        _number("cost_per_attempt", self.cost_per_attempt)
        _number("cost_per_km", self.cost_per_km)


@dataclass(frozen=True)
class EconomicsInputs:
    """Complete scenario assumptions; all monetary numbers use currency_unit.

    `capex` is total fleet acquisition/infrastructure spend at month zero.
    `monthly_opex` contains caller-defined recurring line items, including
    electricity, maintenance, labor, insurance, battery replacement,
    infrastructure, communications, computing, failed-delivery handling, and
    regulatory/administrative costs as applicable. `delivery_cost` and
    `km_cost` are additional variable rates per attempted delivery and km.
    """

    currency_unit: str
    capex: Mapping[str, float]
    monthly_opex: Mapping[str, float]
    delivery_cost: float
    km_cost: float
    fleet_size: int
    attempts_per_month: float
    success_rate: float
    km_per_attempt: float
    kg_per_successful_delivery: float
    revenue_per_successful_delivery: float
    months: int
    capex_life_months: int
    monthly_capacity_per_drone: float
    annual_discount_rate: float
    alternatives: tuple[Alternative, ...] = ()

    def __post_init__(self) -> None:
        if not isinstance(self.currency_unit, str) or not self.currency_unit.strip():
            raise ValueError("currency_unit must be explicitly supplied")
        _items("capex", self.capex)
        _items("monthly_opex", self.monthly_opex)
        for name in ("delivery_cost", "km_cost", "attempts_per_month", "km_per_attempt",
                     "kg_per_successful_delivery", "revenue_per_successful_delivery",
                     "monthly_capacity_per_drone", "annual_discount_rate"):
            _number(name, getattr(self, name))
        if type(self.fleet_size) is not int or self.fleet_size <= 0:
            raise ValueError("fleet_size must be a positive integer")
        if type(self.months) is not int or self.months <= 0:
            raise ValueError("months must be a positive integer")
        if type(self.capex_life_months) is not int or self.capex_life_months <= 0:
            raise ValueError("capex_life_months must be a positive integer")
        if type(self.success_rate) not in (int, float) or not math.isfinite(self.success_rate) or not 0 <= self.success_rate <= 1:
            raise ValueError("success_rate must be finite and in [0, 1]")
        if self.kg_per_successful_delivery <= 0:
            raise ValueError("kg_per_successful_delivery must be positive")
        if self.monthly_capacity_per_drone <= 0:
            raise ValueError("monthly_capacity_per_drone must be positive")
        if not isinstance(self.alternatives, tuple) or any(not isinstance(a, Alternative) for a in self.alternatives):
            raise ValueError("alternatives must be a tuple of Alternative values")
        if len({a.name for a in self.alternatives}) != len(self.alternatives):
            raise ValueError("alternative names must be unique")


@dataclass(frozen=True)
class EconomicsReport:
    label: str
    currency_unit: str
    capex_total: float
    capex_allocated: float
    monthly_opex_total: float
    operating_cost_total: float
    total_allocated_cost: float
    attempts: float
    successful_deliveries: float
    delivered_km: float
    delivered_kg_km: float
    cost_per_drone: float
    cost_per_successful_delivery: float | None
    cost_per_km: float | None
    cost_per_kg_km: float | None
    revenue_total: float
    revenue_per_delivery: float
    contribution_margin_per_delivery: float | None
    contribution_margin_total: float
    break_even_successful_deliveries: float | None
    fleet_utilization: float
    roi: float | None
    npv: float
    alternatives: tuple[dict, ...]

    def as_dict(self) -> dict:
        """Return deterministic JSON-compatible output with explicit labels."""
        return {
            "label": self.label,
            "currency_unit": self.currency_unit,
            "accounting": {
                "capex_total": self.capex_total,
                "capex_allocated": self.capex_allocated,
                "monthly_opex_total": self.monthly_opex_total,
                "operating_cost_total": self.operating_cost_total,
                "total_allocated_cost": self.total_allocated_cost,
            },
            "volume": {
                "attempts": self.attempts,
                "successful_deliveries": self.successful_deliveries,
                "delivered_km": self.delivered_km,
                "delivered_kg_km": self.delivered_kg_km,
            },
            "unit_economics": {
                "cost_per_drone": self.cost_per_drone,
                "cost_per_successful_delivery": self.cost_per_successful_delivery,
                "cost_per_km": self.cost_per_km,
                "cost_per_kg_km": self.cost_per_kg_km,
                "revenue_per_delivery": self.revenue_per_delivery,
                "contribution_margin_per_delivery": self.contribution_margin_per_delivery,
                "break_even_successful_deliveries": self.break_even_successful_deliveries,
            },
            "business_scenarios": {
                "revenue_total": self.revenue_total,
                "contribution_margin_total": self.contribution_margin_total,
                "fleet_utilization": self.fleet_utilization,
                "roi": self.roi,
                "npv": self.npv,
            },
            "alternatives": list(self.alternatives),
            "assumption_disclosure": "Caller-supplied scenario values; not market prices or measured business performance.",
        }


def evaluate(inputs: EconomicsInputs) -> EconomicsReport:
    """Evaluate fleet economics over a horizon, without external dependencies."""
    if not isinstance(inputs, EconomicsInputs):
        raise TypeError("inputs must be EconomicsInputs")
    capex_items = _items("capex", inputs.capex)
    opex_items = _items("monthly_opex", inputs.monthly_opex)
    capex = math.fsum(value for _, value in capex_items)
    monthly_opex = math.fsum(value for _, value in opex_items)
    attempts = inputs.attempts_per_month * inputs.months
    successes = attempts * inputs.success_rate
    km = attempts * inputs.km_per_attempt
    kg_km = successes * inputs.kg_per_successful_delivery * inputs.km_per_attempt
    allocated_capex = capex * min(inputs.months / inputs.capex_life_months, 1.0)
    variable_cost = attempts * (inputs.delivery_cost + inputs.km_cost * inputs.km_per_attempt)
    operating_total = monthly_opex * inputs.months + variable_cost
    total_cost = allocated_capex + operating_total
    revenue = successes * inputs.revenue_per_successful_delivery
    cost_per_success = total_cost / successes if successes else None
    cost_per_km = total_cost / km if km else None
    cost_per_kg_km = total_cost / kg_km if kg_km else None
    variable_per_success = ((inputs.delivery_cost + inputs.km_cost * inputs.km_per_attempt) /
                            inputs.success_rate) if inputs.success_rate else None
    margin_per_success = (inputs.revenue_per_successful_delivery - variable_per_success
                          if variable_per_success is not None else None)
    fixed_allocated = allocated_capex + monthly_opex * inputs.months
    break_even = (fixed_allocated / margin_per_success
                  if margin_per_success is not None and margin_per_success > 0 else None)
    capacity = inputs.fleet_size * inputs.monthly_capacity_per_drone * inputs.months
    utilization = attempts / capacity
    roi = (revenue - total_cost) / total_cost if total_cost > 0 else None

    monthly_net = (inputs.attempts_per_month * inputs.success_rate *
                   inputs.revenue_per_successful_delivery -
                   monthly_opex - inputs.attempts_per_month *
                   (inputs.delivery_cost + inputs.km_cost * inputs.km_per_attempt))
    monthly_rate = (1 + inputs.annual_discount_rate) ** (1 / 12) - 1
    discounted_operating = math.fsum(monthly_net / ((1 + monthly_rate) ** month)
                                     for month in range(1, inputs.months + 1))
    npv = discounted_operating - capex

    alternatives = tuple({
        "label": ALTERNATIVE_LABEL,
        "name": alt.name,
        "fictional": True,
        "cost_per_attempt": alt.cost_per_attempt,
        "cost_per_km": alt.cost_per_km,
        "scenario_cost_total": attempts * (alt.cost_per_attempt + alt.cost_per_km * inputs.km_per_attempt),
    } for alt in inputs.alternatives)

    values = (capex, allocated_capex, monthly_opex, operating_total, total_cost, attempts,
              successes, km, kg_km, revenue, utilization, npv)
    if not all(math.isfinite(v) for v in values):
        raise ValueError("scenario arithmetic overflowed; reduce input magnitudes")
    return EconomicsReport(
        LABEL, inputs.currency_unit, capex, allocated_capex, monthly_opex, operating_total,
        total_cost, attempts, successes, km, kg_km, total_cost / inputs.fleet_size,
        cost_per_success, cost_per_km, cost_per_kg_km, revenue,
        inputs.revenue_per_successful_delivery, margin_per_success,
        revenue - variable_cost, break_even, utilization, roi, npv, alternatives,
    )
