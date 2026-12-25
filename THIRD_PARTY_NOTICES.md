# DTM2020 provenance and rights review

DTM2020 is a thermosphere model developed by CNES in the SWAMI project.
This C++ implementation follows the operational and research routines and
uncertainty model from [SWAMI MCM](https://github.com/swami-h2020-eu/mcm).
The validation reference revision is `a488a7c9d030bfbe86e88ab3d28a7ec5589b92e0`.

The [upstream terms](https://github.com/swami-h2020-eu/mcm/blob/a488a7c9d030bfbe86e88ab3d28a7ec5589b92e0/LICENSE)
address academic, noncommercial use and restrict copying, modification and
dissemination of the software and supporting data. The repository license
notice cannot establish permission for the translation or redistribution.
Confirm applicable permissions with the rights holders before use or release,
including code, test vectors, data and intended downstream applications.

The library does not include the operational or research coefficient tables.
Obtain authorized data separately. The optional Fortran comparison requires
a separately supplied local reference tree and permission for the documented
temporary adaptations. The offline regression coefficients are synthetic.
