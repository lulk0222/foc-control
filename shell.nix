{ pkgs ? import (builtins.fetchTarball {
  # nixos-26.11.
  url = "https://github.com/NixOS/nixpkgs/archive/ddb397fda8b255035d717e1d2b9170f57a8edfc7.tar.gz";
  sha256 = "0yfbj9wd1yr6njyzmhcyzfsmc669z8a501ap3364nynj9xs6pk0v";
}) {
  config.allowUnfreePredicate = pkg:
    (pkg.pname or "") == "segger-jlink";
} }:

let
  jlink = (pkgs.segger-jlink.override {
    acceptLicense = true;
    headless = true;
  }).overrideAttrs (_: {
    version = "886";
    src = assert pkgs.stdenv.hostPlatform.system == "x86_64-linux";
      # fetchurl adds curl -C -, which is incompatible with SEGGER's POST.
      # Keep the archive hash check, but download without resuming.
      pkgs.runCommand "JLink_Linux_V886_x86_64.tgz" {
        nativeBuildInputs = [ pkgs.curl ];
        SSL_CERT_FILE = "${pkgs.cacert}/etc/ssl/certs/ca-bundle.crt";
        outputHashAlgo = "sha256";
        outputHashMode = "flat";
        outputHash = "81edc6dea3490434ac2c060fc8d731ed790b21741fdf235e274a768e0f8c2ec0";
        impureEnvVars = pkgs.lib.fetchers.proxyImpureEnvVars;
        preferLocalBuild = true;
      } ''
        curl --fail --location --retry 3 \
          --data 'accept_license_agreement=accepted' \
          --output "$out" \
          'https://www.segger.com/downloads/jlink/JLink_Linux_V886_x86_64.tgz'
      '';
    # headless installs only the library; add flashing and debugging tools.
    postInstall = ''
      cp -r JLinkExe JLinkGDBServerCLExe ETC Firmwares $out/opt/SEGGER/JLink/
      mkdir -p $out/bin
      ln -s $out/opt/SEGGER/JLink/JLinkExe $out/bin/JLinkExe
      ln -s $out/opt/SEGGER/JLink/JLinkGDBServerCLExe $out/bin/JLinkGDBServerCLExe
    '';
  });
in
pkgs.mkShell {
  packages = with pkgs; [
    gcc-arm-embedded
    openocd
    jlink
    nodejs
    cmake
    ninja
    gnumake
    python3
    plantuml
    git
  ];

  shellHook = ''
    if ! git -C ${pkgs.lib.escapeShellArg (toString ./.)} submodule update --init --recursive; then
      echo "Failed to initialize Git submodules" >&2
      exit 1
    fi
    project_dir=${pkgs.lib.escapeShellArg (toString ./.)}
    venv_dir="$project_dir/.venv"
    if [ ! -f "$venv_dir/bin/activate" ]; then
      ${pkgs.python3}/bin/python3 -m venv "$venv_dir" || exit 1
    fi
    source "$venv_dir/bin/activate" || exit 1
    if ! cmp -s "$project_dir/requirements.txt" "$venv_dir/requirements.txt"; then
      python -m pip install -r "$project_dir/requirements.txt" || exit 1
      cp "$project_dir/requirements.txt" "$venv_dir/requirements.txt" || exit 1
    fi
    echo "STM32 development environment"
    arm-none-eabi-gcc --version | head -n 1
  '';
}

