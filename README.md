## Troubleshooting

### clangd

To make clangd work with arm-none-eabi you need to add --query-driver=/usr/bin/arm-none-eabi* to your clangd command. Check how to do that on your specific IDE.

## License

This project is released under the MIT License (see `LICENSE`), except
`sim/src/basic.cpp`, which is adapted from MuJoCo's sample code,
Copyright 2021 DeepMind Technologies Limited, and licensed under the
Apache License 2.0 (see `LICENSES/Apache-2.0.txt`).
