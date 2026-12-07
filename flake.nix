{
  description = "Build environment for the STM32 voice-coil balance controller";

  inputs.nixpkgs.url = "github:NixOS/nixpkgs/nixos-unstable";

  outputs = { nixpkgs, ... }:
    let
      systems = [
        "x86_64-linux"
        "aarch64-linux"
        "x86_64-darwin"
        "aarch64-darwin"
      ];
      forAllSystems = nixpkgs.lib.genAttrs systems;
    in
    {
      packages = forAllSystems (system:
        let
          pkgs = import nixpkgs { inherit system; };
          buildTools = import ./nix/build-tools.nix { inherit pkgs; };
        in
        let
          buildToolsEnv = pkgs.buildEnv {
            name = "voice-coil-balance-build-tools";
            paths = buildTools;
          };
        in
        {
          build-tools = buildToolsEnv;
          default = buildToolsEnv;
        });

      devShells = forAllSystems (system:
        let
          pkgs = import nixpkgs { inherit system; };
          buildTools = import ./nix/build-tools.nix { inherit pkgs; };
        in
        {
          default = pkgs.mkShell {
            packages = buildTools;
          };
        });
    };
}
