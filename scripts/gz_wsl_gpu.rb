# Keeps Gazebo's window from crashing on the graphics card under WSL (loaded through RUBYOPT by with-gpu and docker-compose.yml).
#
# "gz sim" is a Ruby program that forks the server and the window. While the window connects to the
# card, NVIDIA's driver runs a small helper program; when that ends, Ruby wakes its main thread with
# SIGVTALRM, the wait on /dev/dxg is cut short, and the driver drops the card ("D3D12: Removing Device").
# The forked processes run Gazebo's own code and do not need that signal, so they ignore it.
# The parent keeps it: it needs it to react to Ctrl-C.
require 'fiddle'

module GzWslGpu
  SIGVTALRM = 26
  SIG_IGN = 1

  def _fork
    pid = super
    if pid.zero?
      Fiddle::Function.new(Fiddle::Handle::DEFAULT['signal'],
                           [Fiddle::TYPE_INT, Fiddle::TYPE_VOIDP], Fiddle::TYPE_VOIDP).call(SIGVTALRM, SIG_IGN)
    end
    pid
  end
end
Process.singleton_class.prepend(GzWslGpu)
