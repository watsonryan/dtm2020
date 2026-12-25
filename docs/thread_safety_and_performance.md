# Batch evaluation and profiles

Load a model once and share it across callers. Copies of `OperationalModel` and `ResearchModel` share immutable coefficients. Each evaluation has its own working storage, including the mutable activity vector used internally by the research algorithm. A `Profile` owns its prepared data and can outlive its source model.

## Independent samples

Use a batch when multiple inputs change. The following fragments continue the [operational example](../README.md) after loading `model` and creating `query`. Include `<array>` for the buffers.

```cpp
std::array points{query, query};
points[1].local_solar_time_hours = 17;
std::array<dtm2020::Sample, 2> samples{};
auto result = model->evaluate_batch(points, samples);
if (!result) {
  std::cerr << "Failed at row " << result.error().index << ' '
            << dtm2020::FormatError(result.error().error) << '\n';
  return 3;
}
std::cout << samples[1].mass_density_kg_m3() << " kg/m^3\n";
```

Both spans are borrowed for the call. An empty input succeeds. A short output span fails before any write with index zero. If row i fails, entries [0, i) contain valid samples and the failing row and subsequent entries are untouched. Extra space after the last query is untouched on success. The implementation runs in input order on the calling thread.

## A vertical sweep

When only altitude changes, prepare a profile. The initial query must be valid, including its altitude. Preparation computes boundary temperatures, gradients, composition and the basis required for any subsequent MCM nitrogen transition. Sampling below 150 km after preparing at 400 km retains that transition.

```cpp
auto profile = model->prepare_profile(query);
if (!profile) {
  std::cerr << dtm2020::FormatError(profile.error()) << '\n';
  return 4;
}
for (double km : {130., 150., 250., 400., 800.}) {
  auto layer = profile->evaluate(km);
  if (!layer) {
    std::cerr << dtm2020::FormatError(layer.error()) << '\n';
    return 5;
  }
  std::cout << km << " km  " << layer->mass_density_kg_m3() << " kg/m^3\n";
}
```

Prepare another profile if location, local time, day or weather changes. Loading and profile preparation allocate owned storage. Successful scalar, batch and prepared evaluations use caller buffers and local working memory. Error diagnostics can allocate.

## Concurrency

Concurrent const calls may share a model or profile. Keep inputs stable, use distinct output buffers per worker and do not move or destroy an object while a call uses it. No background workers or global logging configuration are created by the library.

The [modern API test](../tests/modern_api_test.cpp) compares all fields in parallel against sequential results, including the two transition settings, mixed research histories and profile lifetime. A [second test](../tests/thread_safety_smoke_test.cpp) partitions 1,024 operational queries among workers. Run the host's `tsan` preset for race detection where supported. See [benchmark results](perf_baseline.md) for measured costs.
