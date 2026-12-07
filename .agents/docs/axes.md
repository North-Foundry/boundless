# Axes

An `AxisSpace` is an immutable ordered collection of uniquely named axes. Axis identifiers are zero-based indices assigned in declaration order and scoped to the axis space. Names are case-sensitive and must be nonempty with no surrounding whitespace or control characters. Resolve names during configuration and use indices for repeated access.

An axis declares a kind and a unit. Linear axes default to millimeters, rotary axes to degrees, and generic axes can carry application-defined units. Rotary values are continuous coordinates. Interpolating from 350 degrees to 10 degrees passes through 180 degrees at halfway.

Axis spaces are compatible when their ordered axis definitions are equal, including names, kinds, and units. Separately built spaces with the same definitions are compatible. `Position` binds a finite mathematical point to its axis space and exposes coordinates by axis name, index, or a read-only ordered slice.

Shared progress interpolates mixed-unit components independently. The kernel defines no physical distance or feed rate across them.

The default Euclidean metric accepts a space consisting entirely of linear millimeter axes or entirely of rotary degree axes. This rule applies to every declaration, including stationary axes. Degree lengths measure distance in continuous coordinate space. Explicit duration remains available for mixed and generic spaces.
