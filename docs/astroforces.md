# Operational weather in Astroforces

DTM2020 accepts four prepared inputs. A time-dependent provider must choose the right source series and apply the lags before calling the model. The [SWAMI instructions](https://github.com/swami-h2020-eu/mcm/blob/a488a7c9d030bfbe86e88ab3d28a7ec5589b92e0/docs/dtm2020.rst#L57-L85) describe these inputs and require interpolation of ap before conversion to Kp.

| DTM query field | Astroforces at `76ff83e` | Revised Astroforces mapping |
|---|---|---|
| `f107_previous_day` | Generic daily flux | Interpolate `F10.7_OBS` at t − 24 h |
| `f107_average` | Centered mean | Interpolate `F10.7_OBS_LAST81` at t |
| `kp_delayed_3h` | Current three-hour Kp | Interpolate ap at t − 3 h, then convert to Kp |
| `kp_mean_24h` | Calendar-day Kp summary | Average eight Kp samples at delays of 3 through 24 h |

The companion changes live in the separate Astroforces repository. Check that the installed provider supplies `WeatherIndices::dtm2020`. Upgrading the DTM2020 library alone leaves the calling application's time sampling unchanged.

## Time tags and coverage

The provider uses the [CelesTrak observation times](https://celestrak.org/SpaceData/SpaceWx-format.php) for daily flux, 17 UTC before June 1, 1991 and 20 UTC thereafter. It assigns the same time to each trailing mean. Each three-hour ap value is tagged at the beginning of its UTC bin. After linear interpolation, the provider maps ap to Kp by linear interpolation between the thirds in [Matzka et al., Table 3](https://gfzpublic.gfz.de/rest/items/item_5004610_3/component/file_5007000/content#page=8). Tagging the means and bins and sampling eight Kp values are adapter conventions. SWAMI accepts the prepared numbers.

Missing history, gaps, extrapolation and stale snapshots cause an explicit error. The separate DTM flux flag describes the contributing solar records. Other models retain their own weather fields, including the centered mean for NRLMSIS. A static provider repeats the configured flux, mean and Kp for all epochs.

## Reproduce a midnight step

Use daily flux 110 and Kp 1 on December 31 and January 1. On January 2 set daily flux to 140 and all eight Kp slots to 7. Hold both 81-day series at 120. At 00 UTC on January 2, 2024, compare the former and revised inputs at 400 km on the equator at longitude 0°.

```sh
build/release/dtm2020_cli --si /path/to/DTM_2020_F107_Kp.dat 400 0 0 0 2 140 120 7 7
build/release/dtm2020_cli --si /path/to/DTM_2020_F107_Kp.dat 400 0 0 0 2 110 120 1 1
```

With the [reference table](../validation/reference.json) the densities are about 3.019 × 10⁻¹² and 1.042 × 10⁻¹² kg/m³ respectively.

## Half-hour comparison for 2024

A local AppleClang 17 comparison used the same position and operational table for both adapters. It evaluated all 17,568 half-hour UTC epochs of 2024. The weather archive was `SW-Last5Years.csv` with SHA-256 `4fb6e4a34caa150a4a5acf33cde89c82dada5f175e5b9cec1871bcce511875d7`. This snapshot includes interpolated solar records.

An independent calculation reconstructed each mapping from the CSV with rational arithmetic. Every revised input agreed to within 5.69 × 10⁻¹⁴ in its own units. For each mapping the adapter matched direct evaluation of temperature and SI mass density at every epoch. The Astroforces tests retain three cases covering January 1, the May storm and the July maximum.

The statistic below is 100 × |ρ(former) / ρ(revised) − 1|. It measures the combined effect of changing the four inputs at this location. Evaluating physical accuracy would require independent density observations.

| Solar record selection | Epochs | Median | p95 | Maximum | Over 10% |
|---|---:|---:|---:|---:|---:|
| All records | 17,568 | 7.81% | 26.35% | 236.26% | 6,900 |
| Both mappings marked observed | 17,385 | 7.86% | 26.44% | 236.26% | 6,886 |

The largest change occurred at 20 UTC on July 31. At this exact solar time the delayed driver used the July 30 observation of 400.7 solar flux units. The former mapping yielded 4.83125 × 10⁻¹² kg/m³ and the revised mapping yielded 1.43676 × 10⁻¹² kg/m³.
