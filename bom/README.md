# Bill of materials

[Open the CSV](bom.csv) to filter by status. Each row represents one component type. The purchase records include earlier selections so that an obsolete item can be identified without including it in the current build.

- **Prototype** identifies hardware in the working configuration. **Bench** identifies equipment used for testing.
- **Optional** identifies sensor hardware outside the V7 motion loop. **Superseded** and **Rejected** rows are excluded from the prototype subtotal.
- **CAD only** identifies an earlier model or reference component. The purchased GY-521 and level converter were left disconnected.

## Reading the numbers

`qty` counts pieces for one platform where known. `order_qty` counts purchase units, and `per_unit` gives pieces per purchase unit. A pack of 12 is one purchase unit. `unit_cost_usd` is the recorded price per purchase unit before any separate discount. `net_usd` is order quantity × unit price less the recorded discount, before tax, freight or tariffs. Blank cells mean unknown or inapplicable.

| Priced items | USD |
| --- | ---: |
| Uno R3 | 27.60 |
| Six SER0046 servos at $6.90 | 41.40 |
| **Controller and servo subtotal** | **69.00** |
| One 12-pack of rod ends after $2.64 discount | 19.38 |
| **Controller, servos and rod-end pack** | **88.38** |

Printed material, remaining hardware, bench equipment and wiring costs are incomplete. Neither subtotal is a complete build cost. The historical servo order records the original amount before any return credit.

## Part identification

The order labels confirm the board identifiers and DigiKey numbers. Manufacturer links identify the products when marketplace variants are unavailable. The SparkFun board is a catalog match by description. The selected rod-end option reads **SA3T/K M3** despite the mixed title. I installed the ordered SA3T/K M3 pack. The [earlier project link](https://www.amazon.com/dp/B0CHNHW2ND) is a candidate because the order image omits the ASIN. Confirm the selected option and seller before reordering. Do not substitute the old SI3T/K female option or infer interchangeability from an M3 label alone.

## CAD quantities

`cad_qty` counts occurrences in each historical assembly (A and B agree), including repeated subassemblies. I installed the fasteners per CAD, so their build quantities come from these counts. The exact fastener purchase sources are unconfirmed. The 12 instances of assembly 004 already contain 24 washers. There is no separate nut identifier in the STEP product list. The 12 reference joints and six older motors describe the original CAD and must not be added to the current build.

The CAD references for purchased hardware identify the modeled parts. Verify the installed fastener sizes, material and fit before ordering replacements.
