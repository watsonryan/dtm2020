# Licensing and release review

The existing [repository notice](../LICENSE) states GPL version 3 and links to the GNU license text. This modernization leaves that notice unchanged. The installed package includes it and the [provenance notice](../THIRD_PARTY_NOTICES.md).

The implementation follows SWAMI MCM routines. The [upstream license at the reference revision](https://github.com/swami-h2020-eu/mcm/blob/a488a7c9d030bfbe86e88ab3d28a7ec5589b92e0/LICENSE) contains restrictions on use, copying, modification and dissemination, including supporting data. The repository notice alone cannot establish the necessary permissions.

Before release, confirm the rights for the C++ translation, intended uses, redistribution terms and required notices with the rights holders. Include reference-derived fixtures and the temporary adaptations used by the [Fortran harness](validation.md) in that review. Determine the appropriate complete license materials for a distribution once the terms are established.

Model coefficient tables and the upstream source tree remain external. The offline synthetic coefficients are for software tests only.
