# tagtagtag-ears
Linux driver for tagtagtag ears

Creates `/dev/ear0` (left, looking at the rabbit) and `/dev/ear1` (right) to drive tagtagtag ears.

Positions go from 0 to 16: 0 is vertical, 10 is horizontal. The missing hole of the encoder wheel is between positions 13 and 14.

## Installation

Needs the kernel headers and `dtc` (package `device-tree-compiler`).

    make
    sudo make install

This adds:

    dtoverlay=tagtagtag-ears

to /boot/config.txt (/boot/firmware/config.txt on Bookworm and later)

    reboot

## Usage

A single process can open `/dev/ear0` (resp. `/dev/ear1`). Any further access will fail with `EBUSY`.

The following commands are accepted:

- `'.'`             NOP
- `'+' <count>`     Move ear <count> steps forwards (count from 0 to 255)

Example:

    echo -n -e '+\x03' > /dev/ear0

will move the ear 3 steps forward

- `'-' <count>`     Move ear <count> steps backwards (count from 0 to 255)

Example:

    echo -n -e '-\x03' > /dev/ear0

will move the ear 3 steps backward

- `'>' <position>`  Move ear forward until <position> % 17 is reached. If position >= 17, perform <position> / 17 additional turns.
If position is unknown, perform a detection running forward.

Example:

    echo -n -e '>\x03' > /dev/ear0

will move the ear forward to position 3.

- `'<' <position>`  Move ear backward until <position> % 17 is reached. If position >= 17, perform <position> / 17 additional turns.
If position is unknown, perform a detection running backward.

Example:

    echo -n -e '<\x03' > /dev/ear0

will move the ear backward to position 3.

When the position is unknown, the detection turns until the missing hole, then the ear takes the shortest way to <position> % 17, followed by the additional turns in the requested direction.

- `'?'`             Get position or -1 if unknown (to be read from device)

Example:

    echo -n -e '>\x03?' > /dev/ear0 && dd if=/dev/ear0 of=/dev/stdout count=1 bs=1

will output '\x03' after ear has been moved to position 3.

- `'!'`             Get position, running a position detection if required (forward). After the detection, the ear goes back to the position it was at.

Any other command fails with `EINVAL`. A command and its parameter may be written in one or two `write()` calls.

The byte read is a position (0-16), 255 (-1, unknown position) or `'m'` (moved by hand).

## Detecting user moves and blocking I/O

Detecting user moves is achieved by reading `/dev/ear*`. Read blocks until ear is moved (it will then return 'm') or a get position command is invoked.
Once a 'm' is read, it will block until an additional movement occurs. A move command replaces an unread 'm' with the position before the move; '?' and '!' replace it with their answer.

With `O_NONBLOCK`, read and write fail with `EAGAIN` instead of blocking.

Writing will block if the ear is not idle. Most commands will set the ear in a non-idle state, thus '.' can be used to block until the command ends.
Compare:

     echo -n -e '+\x0A' > /dev/ear0

with:

     echo -n -e '+\x0A.' > /dev/ear0

The first line returns immediately. The second line blocks until the ear moved the requested steps.

## Broken ears

Ears are tested on start-up (ears perform a full turn which is also used to determine ear position).
If, during this test, no falling GPIO interrupt is received within 4 seconds, the ear is considered broken:
any further write fails with `EIO`, reading returns EOF and `poll()` returns `POLLHUP`.

After the test, a missing interrupt for 4 seconds stops the motors and makes the position unknown (`'!'` then answers -1).
