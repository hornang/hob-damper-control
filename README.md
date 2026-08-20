# hob-damper-control

A project to connect a hob extractor to a negative pressure air duct using a controlled damper.

## Problem

Modern homes in Norway are increasingly built with balanced mechanical ventilation systems, where a central heat recovery unit handles all air intake and exhaust. This is in contrast to older approaches: natural ventilation (relying on chimney draft and wall vents) or exhaust-only central ventilation (which draws air out of kitchens and bathrooms while fresh air enters through wall vents).

In houses with natural ventilation, adding a kitchen extractor with a built-in fan is straightforward — it simply exhausts air through the wall or roof, and the outgoing air is replaced by fresh air entering through the wall vents.

For balanced ventilation, there are two common approaches for regular kitchen hoods. The first is direct exhaust through a dedicated duct with the hood's own fan — but since no compensating intake is provided automatically, the central ventilation unit needs a boost signal from the hood to increase fresh air supply, or a window must be opened. The more common approach is to use a passive extractor: a hood with a damper but no fan of its own, connected to a dedicated kitchen exhaust inlet on the central ventilation unit. The kitchen exhaust bypasses the heat exchanger to avoid contaminating it with grease and cooking fumes. The damper keeps the duct sealed when the hood is idle, and the central unit handles all air movement.

Hob extractors — downdraft extractors integrated into or mounted beside the cooktop — are a different story. Every model on the market is built around its own motorized fan, designed either for recirculation through a grease and carbon filter, or for direct exhaust through a dedicated duct.

No passive hob extractor models exist with a simple damper for use with balanced ventilation systems. This leaves a gap: if you want a hob extractor that exhausts air out, would rather not add a separate exhaust penetration through the building envelope, and already have a balanced ventilation system, there is no off-the-shelf solution that works correctly.

![Extractor hob](https://www.ikea.com/us/en/images/products/foernebo-induction-cooktop-w-downdraft-vent__1233852_ph190776_s5.jpg)

