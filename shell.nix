{
  pkgs ? import <nixpkgs> { },
}:

pkgs.mkShell {
  name = "sculpt-keycaps";

  nativeBuildInputs = [
    pkgs.makeWrapper
  ];

  buildInputs = [
    pkgs.python313
    pkgs.python313Packages.pip
    pkgs.qt6.qtbase
    pkgs.qt6.qtsvg
    pkgs.qt6.qtwayland
    pkgs.stdenv.cc.cc.lib
    pkgs.mesa
    pkgs.libGL
    pkgs.libGLU
    pkgs.expat
    pkgs.zlib
    pkgs.fontconfig
    pkgs.freetype
    pkgs.xorg.libX11
    pkgs.xorg.libXext
    pkgs.xorg.libXrender
    pkgs.xorg.libXi
    pkgs.xorg.libXmu
    pkgs.xorg.libXt
    pkgs.xorg.libxcb
    pkgs.xorg.xcbutil
    pkgs.xorg.xcbutilkeysyms
  ];

  shellHook = ''
    export LD_LIBRARY_PATH=$(find ${pkgs.stdenv.cc.cc.lib} ${pkgs.mesa} ${pkgs.libGL} ${pkgs.libGLU} ${pkgs.expat} ${pkgs.zlib} ${pkgs.fontconfig} ${pkgs.freetype} ${pkgs.xorg.libX11} ${pkgs.xorg.libXext} ${pkgs.xorg.libXrender} ${pkgs.xorg.libXi} ${pkgs.xorg.libXmu} ${pkgs.xorg.libXt} ${pkgs.xorg.libxcb} ${pkgs.xorg.xcbutil} ${pkgs.xorg.xcbutilkeysyms} ${pkgs.qt6.qtbase} -name "*.so*" -type f | xargs -I{} dirname {} | sort -u | tr '\n' ':')$LD_LIBRARY_PATH

    if [ ! -d ".venv" ]; then
      echo "Creating venv..."
      python -m venv --system-site-packages .venv
      source .venv/bin/activate
      pip install cadquery==2.7.0 cadquery-ocp==7.8.1.1.post1 numpy ezdxf fonttools
    else
      source .venv/bin/activate
    fi

    echo "=== Sculpt Keycaps ==="
    python --version
  '';
}
