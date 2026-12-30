"""Named stations and simulated scale readings for the AEROX demo."""
COORDS = [(0,0),(6,0),(5,4),(0,6),(-5,4),(0,-6),(6,-5),(-6,-4)]
LABELS = 'ABCDEFGH'
GRAMS = dict(zip(LABELS[1:], (200, 350, 500, 520, 650, 150, 450)))
INVENTORY = "   ".join(f"{pad} {g}g" for pad, g in GRAMS.items())


def package(point, fallback, dimensions):
    if tuple(point) not in COORDS[1:]:
        return "A" if tuple(point) == COORDS[0] else str(point), fallback, dimensions
    label = LABELS[COORDS.index(tuple(point))]
    # Fixed 20 x 10 cm footprint, height follows volume at 250 kg/m³.
    grams = GRAMS[label]
    return label, grams / 1000, (20., 10., grams / 50)
