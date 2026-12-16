# OTBN

The OTBN is a single, exclusive crypto coprocessor that executes firmware
loaded into IMEM over data in DMEM.  Algorithm selection lives in the
firmware, so the kernel side exposes a raw engine interface and the crypto
schemes are implemented in userspace.

```
drivers/misc/otbn/
├── kernel/     # misc driver: /dev/otbn, entropy service, Kconfig, Makefile
└── README.md
```

## Kernel side

`kernel/linkedsemi-otbn.c` registers `/dev/otbn` and moves IMEM/DMEM/commands
through ioctls.  The UAPI lives in `include/uapi/linux/linkedsemi-otbn.h`.

Enable with `CONFIG_LINKEDSEMI_OTBN` (tristate).  The device tree node is
described in `Documentation/devicetree/bindings/misc/linkedsemi,otbn.yaml`.

## Userspace side

The userspace SDK (libotbn, ECC/RSA/ECDSA/ECDH/SM2 examples, OpenSSL 3
provider) lives in the separate `linkedsemi-userspace` repository (`otbn/` module).
`otbn/src/otbn_uapi.h` there is a copy of the kernel UAPI for standalone builds; keep
the two in step when the ABI changes.
