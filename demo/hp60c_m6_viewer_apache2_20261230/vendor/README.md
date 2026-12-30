# Vendor runtime files

This public package intentionally excludes the HP60C vendor SDK and RKNN C API headers. Obtain those files from the respective vendors under their own license, then place them in `vendor/` using the directory layout expected by `Makefile`.

Expected directories are `vendor/x86_64-linux-gnu`, `vendor/aarch64-linux-gnu`, and `vendor/include`.
