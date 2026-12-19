// Signal of encoder GPIO when the ear is turning (motors are on) looks like
// this:
//
//14   15   16    0    1    2    3    4    5    6    7    8    9   10   11
//   __   __   __   __   __   __   __   __   __   __   __   __   __   __   __
// _|  |_|  |_|  |_|  |_|  |_|  |_|  |_|  |_|  |_|  |_|  |_|  |_|  |_|  |_|  |
//
// 12  13                  14   15   16    0    1    2    3    4    5    6
//   __   _________________   __   __   __   __   __   __   __   __   __   __
// _|  |_|                 |_|  |_|  |_|  |_|  |_|  |_|  |_|  |_|  |_|  |_|  |
//
// Quick measurements on "normally workings" Tag & TagTag show that:
// signal is high for 0.12-0.15 sec (average 0.13) with the exception of the gap
// where it is high for 0.75 sec (as wide as 4 holes)
// signal is low for 0.06-0.09 sec (average 0.07)
// A complete turn takes 4 seconds.
// The diagram above does take EARS_OFFZERO into account. EARS_OFFZERO allow
// ears to be vertical at 0 and horizontal at 10. Original bytecode
// (nominal.mtl) used a value of 2 (here we use 3) because it counted on high
// positions, which is less precise, and probably a bug as can be seen by trying
// to position ears at 14, 15 and back to 14.
//
// The signal is low for a small period. We get IRQ on falling edge (high to
// low), which is the best moment to stop motors. Nevertheless, inertia can
// bring signal high again. We only transition to idle state when signal is low
// after motors have been stopped. If signal is high when a command is received
// in idle state, we consider ears were moved and position is therefore unknown.

#include <linux/version.h>

/* Timer API renames: timer_delete() and timer_shutdown_sync() (6.2,
 * del_timer() removed in 6.15) and timer_container_of() (6.16, replaces
 * from_timer()). */
#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 2, 0)
#define timer_delete(timer) del_timer(timer)
#define timer_shutdown_sync(timer) del_timer_sync(timer)
#endif
#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 16, 0)
#define timer_container_of(var, callback_timer, timer_fieldname) \
	from_timer(var, callback_timer, timer_fieldname)
#endif
#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/platform_device.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/gpio/consumer.h>
#include <linux/fs.h>
#include <linux/cdev.h>
#include <linux/interrupt.h>
#include <linux/string.h>
#include <linux/sched.h>
#include <linux/wait.h>
#include <linux/uaccess.h>
#include <linux/poll.h>
#include <linux/spinlock.h>
#include <linux/mutex.h>

// Definitions

#define DRV_NAME "tagtagtag-ears"
#define DEVICE_NAME "ear"
#define NUM_HOLES 17
#define BROKEN_TIMEOUT_SECS 4
#define EARS_OFFZERO 3
// Position right after the gap (where detection ends).
#define GAP_POSITION (NUM_HOLES - EARS_OFFZERO)
// Detection gives up after two turns without finding the gap.
#define MAX_DETECTING_HOLES (2 * NUM_HOLES)

// Data structures

enum ear_state_e {
    testing,
    detecting,
    idle,
    running,
    broken,
};

enum detecting_post_state_e {
    goto_position,
    read_position,
};

// Plain ints, no bitfields: a signed 5-bit holes_count wrapped at 16, and an
// unsigned 5-bit new_position truncated the command argument modulo 32.
struct ear_state_testing {
    int forward_position;           // 0-16
    int holes_count;                // 0-17
    ktime_t last_hole_time;
    unsigned long hole_deltas[NUM_HOLES];
};

struct ear_state_detecting {
    int new_position;               // 0-16
    int turns;                      // extra complete turns
    int direction;                  // 1: forward, -1: backward
    int holes_count;                // 0-MAX_DETECTING_HOLES
    enum detecting_post_state_e post_state;
    ktime_t last_hole_time;
};

struct ear_state_idle {
    int position;           // -1 or 0-16
};

struct ear_state_running {
    int position;           // -1 or 0-16
    int direction;          // 1: forward, -1: backward
    unsigned int count;     // number of steps to run for (up to 16 + 15 turns)
};

union ear_state {
    struct ear_state_testing testing;
    struct ear_state_detecting detecting;
    struct ear_state_idle idle;
    struct ear_state_running running;
};

// lock protects everything below it against the interrupt handler and the
// timer; write_lock serializes the writers (it may be held while sleeping).
struct tagtagtagear_data {
    struct cdev cdev;
    bool cdev_added;
    struct device *device;
    struct gpio_desc *encoder_gpio;
    struct gpio_descs *motor_gpios;
    int irq;                        // 0 until requested
    bool initialized;               // lock, wait queues and timer set up
    struct mutex write_lock;
    spinlock_t lock;
	struct timer_list broken_timer;
    bool broken_timer_armed;        // false: a callback already running gives up
    unsigned long detect_boundary_us;
	wait_queue_head_t read_wq;
	wait_queue_head_t write_wq;
    int read_result_available;
    char read_result;
    char pending_command;   // command waiting for its parameter, or 0
    bool opened;
    enum ear_state_e state_e;
    union ear_state state;
};

struct tagtagtagears_data {
    dev_t chrdev;
    struct class *ears_class;
    struct tagtagtagear_data ear[2];
};

// Prototypes
static void start_motors_backward(struct tagtagtagear_data *priv);
static void start_motors_forward(struct tagtagtagear_data *priv);
static void stop_motors(struct tagtagtagear_data *priv);

static void tagtagtagear_broken_timer_cb(struct timer_list *t);
static void reset_broken_timer(struct tagtagtagear_data *priv);
static void stop_broken_timer(struct tagtagtagear_data *priv);

static void transition_to_testing(struct tagtagtagear_data *priv);
static void transition_to_broken(struct tagtagtagear_data *priv);
static void transition_to_idle(struct tagtagtagear_data *priv, int position);
static void transition_to_running(struct tagtagtagear_data *priv, int position, int delta);
static void transition_to_detecting(struct tagtagtagear_data *priv, enum detecting_post_state_e post_state, int direction, int new_position, int turns);
static void give_up(struct tagtagtagear_data *priv);

static void irq_handler_testing(struct tagtagtagear_data *priv);
static void irq_handler_idle(struct tagtagtagear_data *priv);
static void irq_handler_running(struct tagtagtagear_data *priv);
static void irq_handler_detecting(struct tagtagtagear_data *priv);
static irqreturn_t tagtagtagear_irq_handler(int irq, void *dev_id);

static int ear_open(struct inode *inode, struct file *file);
static int ear_release(struct inode *inode, struct file *file);
static ssize_t ear_read(struct file *file, char __user *buffer, size_t len, loff_t *offset);
static ssize_t ear_write(struct file *file, const char __user *buffer, size_t len, loff_t *offset);

static int init_ear(struct device *dev, struct tagtagtagear_data *priv, struct class *ears_class, int major, int minor, const char* encoder_name, const char* motor_name);
static int tagtagtagears_probe(struct platform_device *pdev);
#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 11, 0)
static int tagtagtagears_remove(struct platform_device *pdev);
#else
static void tagtagtagears_remove(struct platform_device *pdev);
#endif

static int position_add(int position, int increment);

// ========================================================================== //
// Motors
// ========================================================================== //

static void start_motors_backward(struct tagtagtagear_data *priv) {
    gpiod_set_value(priv->motor_gpios->desc[0], 0);
    gpiod_set_value(priv->motor_gpios->desc[1], 1);
}

static void start_motors_forward(struct tagtagtagear_data *priv) {
    gpiod_set_value(priv->motor_gpios->desc[0], 1);
    gpiod_set_value(priv->motor_gpios->desc[1], 0);
}

static void stop_motors(struct tagtagtagear_data *priv) {
    gpiod_set_value(priv->motor_gpios->desc[0], 0);
    gpiod_set_value(priv->motor_gpios->desc[1], 0);
}

// ========================================================================== //
// Broken timer
// ========================================================================== //

//
// Callback when timer is fired.
// In testing mode, declare ear as broken.
// In any other mode, transition to idle with unknown position.
// Always stop motors.
//
static void tagtagtagear_broken_timer_cb(struct timer_list *t) {
    struct tagtagtagear_data *priv = timer_container_of(priv, t, broken_timer);
    unsigned long flags;
    spin_lock_irqsave(&priv->lock, flags);
    // Stopped or re-armed while this callback waited for the lock.
    if (!priv->broken_timer_armed || timer_pending(&priv->broken_timer)) {
        spin_unlock_irqrestore(&priv->lock, flags);
        return;
    }
    priv->broken_timer_armed = false;
    stop_motors(priv);
    if (priv->state_e == testing) {
        dev_err(priv->device, "timeout, declaring ear as broken\n");
        transition_to_broken(priv);
    } else {
        dev_err(priv->device, "timeout, giving up (position is thereupon unknown)\n");
        give_up(priv);
    }
    spin_unlock_irqrestore(&priv->lock, flags);
}

// Both called with the lock held. Not timer_delete_sync(): the callback
// takes the lock; broken_timer_armed tells a late callback to give up.
static void reset_broken_timer(struct tagtagtagear_data *priv) {
    priv->broken_timer_armed = true;
    mod_timer(&priv->broken_timer, jiffies + BROKEN_TIMEOUT_SECS * HZ);
}

static void stop_broken_timer(struct tagtagtagear_data *priv) {
    priv->broken_timer_armed = false;
    timer_delete(&priv->broken_timer);
}

// ========================================================================== //
// State transitions
// ========================================================================== //

static int position_add(int position, int increment) {
    int result = position + increment;
    if (result < 0) {
        result += NUM_HOLES;
    } else if (result >= NUM_HOLES) {
        result -= NUM_HOLES;
    }
    return result;
}

// The shortest move to a step count taken modulo NUM_HOLES: -8 to 8.
static int minimal_move(int steps) {
    while (steps > NUM_HOLES / 2) {
        steps -= NUM_HOLES;
    }
    while (steps < -(NUM_HOLES / 2)) {
        steps += NUM_HOLES;
    }
    return steps;
}

// Get position, setting it to unknown if gpio is high.
static int get_idle_position(struct tagtagtagear_data *priv) {
    int is_high = gpiod_get_value(priv->encoder_gpio);
    if (is_high && priv->state.idle.position != -1) {
        // Ear was moved.
        priv->state.idle.position = -1;
        if (priv->read_result_available == 0) {
            priv->read_result_available = 1;
            priv->read_result = 'm';
            wake_up_interruptible(&priv->read_wq);
        }
    }
    return priv->state.idle.position;
}

static void transition_to_testing(struct tagtagtagear_data *priv) {
    priv->state_e = testing;
    memset(&priv->state, 0, sizeof(priv->state));
    reset_broken_timer(priv);
    start_motors_forward(priv);
}

// Readers are woken up too: read() returns 0 (end of file) on a broken ear.
static void transition_to_broken(struct tagtagtagear_data *priv) {
    priv->state_e = broken;
    memset(&priv->state, 0, sizeof(priv->state));
    wake_up_interruptible(&priv->write_wq);
    wake_up_interruptible(&priv->read_wq);
}

static void transition_to_idle(struct tagtagtagear_data *priv, int position) {
    priv->state_e = idle;
    memset(&priv->state, 0, sizeof(priv->state));
    priv->state.idle.position = position;
    wake_up_interruptible(&priv->write_wq);
}

// Stops with an unknown position. A reader waiting for the answer of '!'
// gets -1, instead of waiting forever.
static void give_up(struct tagtagtagear_data *priv) {
    stop_motors(priv);
    if (priv->state_e == detecting && priv->state.detecting.post_state == read_position) {
        priv->read_result_available = 1;
        priv->read_result = -1;
        wake_up_interruptible(&priv->read_wq);
    }
    transition_to_idle(priv, -1);
}

static void transition_to_running(struct tagtagtagear_data *priv, int position, int delta) {
    priv->state_e = running;
    memset(&priv->state, 0, sizeof(priv->state));
    priv->state.running.position = position;
    reset_broken_timer(priv);
    if (delta > 0) {
        priv->state.running.count = delta;
        priv->state.running.direction = 1;
        start_motors_forward(priv);
    } else if (delta < 0) {
        priv->state.running.count = -delta;
        priv->state.running.direction = -1;
        start_motors_backward(priv);
    } else {
        stop_broken_timer(priv);
        stop_motors(priv);  // We need to stop motors if we transitioned from detecting.
        if (priv->read_result_available == 1) {
            priv->read_result = position;
        }
        transition_to_idle(priv, position);
    }
}

static void transition_to_detecting(struct tagtagtagear_data *priv, enum detecting_post_state_e post_state, int direction, int new_position, int turns) {
    int is_high = gpiod_get_value(priv->encoder_gpio);
    priv->state_e = detecting;
    memset(&priv->state, 0, sizeof(priv->state));
    priv->state.detecting.post_state = post_state;
    priv->state.detecting.direction = direction;
    priv->state.detecting.new_position = new_position;
    priv->state.detecting.turns = turns;
    if (is_high) {
        priv->state.detecting.last_hole_time = 0;
    } else {
        priv->state.detecting.last_hole_time = ktime_get_raw();
    }
    reset_broken_timer(priv);
    if (direction > 0) {
        start_motors_forward(priv);
    } else {
        start_motors_backward(priv);
    }
}

// ========================================================================== //
// IRQ Handler
// ========================================================================== //

//
// IRQ Handler in testing state
//
// Count the number of holes, stop at NUM_HOLES.
// For every hole, compute the delta time with the previous FALLING IRQ.
// Eventually, use the average between the maximum "normal" delta and the "gap"
// delta as a boundary for future detection.
//
// If "gap" delta < maximum "normal" delta * 1.5, declare the ear as broken.
//
// At every hole, reset broken ear timer.
//
static void irq_handler_testing(struct tagtagtagear_data *priv) {
    if (priv->state.testing.last_hole_time == 0) {
        priv->state.testing.last_hole_time = ktime_get_raw();
        reset_broken_timer(priv);
    } else {
        ktime_t now = ktime_get_raw();
        if (priv->state.testing.holes_count < NUM_HOLES) {
            priv->state.testing.hole_deltas[priv->state.testing.holes_count] = ktime_us_delta(now, priv->state.testing.last_hole_time);
            priv->state.testing.last_hole_time = now;
            priv->state.testing.holes_count++;

            if (priv->state.testing.holes_count == NUM_HOLES) {
                unsigned long min, max, gap, half_max, first_delta, second_delta;
                int gap_ix = 0;
                int ix;

                // End of forward testing. Stop motors.
                stop_broken_timer(priv);
                stop_motors(priv);
                // We should have 16 approximatively equivalent deltas and one at least twice larger.
                first_delta = priv->state.testing.hole_deltas[0];
                second_delta = priv->state.testing.hole_deltas[1];
                min = min(first_delta, second_delta);
                max = min;
                gap = max(first_delta, second_delta);
                if (second_delta > first_delta) {
                    gap_ix = 1;
                }
                for (ix = 2; ix < NUM_HOLES; ix++) {
                    unsigned long this_delta = priv->state.testing.hole_deltas[ix];
                    if (min > this_delta) {
                        min = this_delta;
                    } else if (gap < this_delta) {
                        max = gap;
                        gap = this_delta;
                        gap_ix = ix;
                    } else if (max < this_delta) {
                        max = this_delta;
                    }
                }
                half_max = max >> 1;
                if (gap < (max + half_max)) {
                    dev_err(priv->device, "gap is not obvious (max = %lu, gap = %lu), declaring ear as broken\n", max, gap);
                    transition_to_broken(priv);
                } else {
                    // if gap_ix was the first delta (0), we ran a full turn and position is 16-EARS_OFFZERO
                    // if gap_ix was the last delta (16), we are at 0-EARS_OFFZERO.
                    int forward_position = NUM_HOLES - 1 - gap_ix - EARS_OFFZERO;
                    if (forward_position < 0) {
                        forward_position += NUM_HOLES;
                    }
                    priv->state.testing.forward_position = forward_position;
                    priv->detect_boundary_us = (max + gap) >> 1;
                    if (priv->detect_boundary_us > 1000000) {
                        dev_warn(priv->device, "Ear is abnormally slow (gap = %lu usec, typically 800ms)\n", gap);
                    }
                    start_motors_backward(priv);
                    reset_broken_timer(priv);
                }
            } else {
                reset_broken_timer(priv);
            }
        } else {
            unsigned long backward_delta = ktime_us_delta(now, priv->state.testing.last_hole_time);
            int broken = 0;
            int position;
            // We were running backward one position to test backward motor.
            // End of backward testing. Stop motors.
            stop_broken_timer(priv);
            stop_motors(priv);
            if (priv->state.testing.forward_position == NUM_HOLES - EARS_OFFZERO) {
                if (backward_delta < priv->detect_boundary_us) {
                    dev_err(priv->device, "Incoherent backward delta, got %lu, expected more than %lu\n", backward_delta, priv->detect_boundary_us);
                    broken = 1;
                }
            } else {
                if (backward_delta > priv->detect_boundary_us) {
                    dev_err(priv->device, "Incoherent backward delta, got %lu, expected less than %lu\n", backward_delta, priv->detect_boundary_us);
                    broken = 1;
                }
            }
            position = position_add(priv->state.testing.forward_position, -1);
            if (broken == 0) {
                if (priv->read_result_available == 1) {
                    priv->read_result = position;
                }
                transition_to_idle(priv, position);
            } else {
                transition_to_broken(priv);
            }
        }
    }
}

//
// IRQ Handler in idle state
//
// User moved the ear. Position is now unknown.
// Signal blocked reader if read_result_available is clear.
//
static void irq_handler_idle(struct tagtagtagear_data *priv) {
    priv->state.idle.position = -1;
    if (priv->read_result_available == 0) {
        priv->read_result_available = 1;
        priv->read_result = 'm';
        wake_up_interruptible(&priv->read_wq);
    }
}

//
// IRQ Handler in running state
//
// Decrement counter and stop motors if it reached zero.
// Update position if it is known.
//
static void irq_handler_running(struct tagtagtagear_data *priv) {
    if (priv->state.running.position != -1) {
        priv->state.running.position = position_add(priv->state.running.position, priv->state.running.direction);
    }
    priv->state.running.count--;
    if (priv->state.running.count == 0) {
        int is_high;
        stop_broken_timer(priv);
        stop_motors(priv);
        is_high = gpiod_get_value(priv->encoder_gpio);
        if (is_high) {
            // Inertia carried the ear past the hole: go back one hole, in
            // the opposite direction. The next hole is counted again.
            priv->state.running.count = 1;
            priv->state.running.direction = -priv->state.running.direction;
            if (priv->state.running.position != -1) {
                priv->state.running.position = position_add(priv->state.running.position, -priv->state.running.direction);
            }
            if (priv->state.running.direction > 0) {
                start_motors_forward(priv);
            } else {
                start_motors_backward(priv);
            }
            reset_broken_timer(priv);
        } else {
            transition_to_idle(priv, priv->state.running.position);
        }
    } else {
        reset_broken_timer(priv);
    }
}

//
// IRQ Handler in detecting state
//
// If elapsed time is greater than detect_boundary_us, we found the gap.
//
static void irq_handler_detecting(struct tagtagtagear_data *priv) {
    ktime_t now = ktime_get_raw();
    if (priv->state.detecting.last_hole_time == 0) {
        // We were between two holes.
        // Synchronize on the next hole in forward direction:
        // if we turn backward, consider the ear was on previous hole
        if (priv->state.detecting.direction < 0) {
            priv->state.detecting.holes_count++;
        }
        priv->state.detecting.last_hole_time = ktime_get_raw();
        reset_broken_timer(priv);
    } else {
        unsigned long delta = (unsigned long) ktime_us_delta(now, priv->state.detecting.last_hole_time);
        priv->state.detecting.holes_count++;
        if (delta <= priv->detect_boundary_us && priv->state.detecting.holes_count > MAX_DETECTING_HOLES) {
            // Two turns without the gap: the boundary measured at start does
            // not fit this ear any more. Do not turn forever.
            stop_broken_timer(priv);
            dev_err(priv->device, "gap not found after %d holes, giving up (position is thereupon unknown)\n", priv->state.detecting.holes_count);
            give_up(priv);
        } else if (delta > priv->detect_boundary_us) {
            // Found gap.
            // We are at -EARS_OFFZERO.
            int running_delta;
            if (priv->state.detecting.post_state == read_position) {
                // We moved priv->state.detecting.holes_count steps before reaching -EARS_OFFZERO
                // Previous position (x) was such: x + priv->state.detecting.holes_count = NUM_HOLES-EARS_OFFZERO
                // x = NUM_HOLES - priv->state.detecting.holes_count - EARS_OFFZERO
                int previous_position = GAP_POSITION - priv->state.detecting.holes_count;
                while (previous_position < 0) {
                    previous_position += NUM_HOLES;
                }
                priv->read_result_available = 1;
                priv->read_result = previous_position;
                wake_up_interruptible(&priv->read_wq);
                // To reach previous position, we need to move further previous_position + EARS_OFFZERO
                running_delta = minimal_move(position_add(previous_position, EARS_OFFZERO));
            } else {
                // To reach new_position, we need to move further new_position + EARS_OFFZERO,
                // the shortest way, then the extra turns in the requested direction.
                running_delta = minimal_move(position_add(priv->state.detecting.new_position, EARS_OFFZERO))
                    + priv->state.detecting.direction * priv->state.detecting.turns * NUM_HOLES;
            }
            transition_to_running(priv, GAP_POSITION, running_delta);
        } else {
            priv->state.detecting.last_hole_time = now;
            reset_broken_timer(priv);
        }
    }
}

static irqreturn_t tagtagtagear_irq_handler(int irq, void *dev_id) {
    struct tagtagtagear_data *priv = dev_id;
    unsigned long flags;
    spin_lock_irqsave(&priv->lock, flags);
    switch (priv->state_e) {
        case testing:
            irq_handler_testing(priv);
            break;

        case idle:
            irq_handler_idle(priv);
            break;

        case running:
            irq_handler_running(priv);
            break;

        case detecting:
            irq_handler_detecting(priv);
            break;

        default:
            // Do nothing.
            break;
    }
    spin_unlock_irqrestore(&priv->lock, flags);
    return IRQ_HANDLED;
}

// ========================================================================== //
// File operations & commands
// ========================================================================== //

// Protocol:
// 1. Can only be opened once
// 2. Writing is blocking/non-blocking depending on the state:
// - in idle mode, writing is non blocking, command is executed and ear might
//   transition to running/detecting
// - in testing/running/detecting mode, writing is blocked until ear is in
//   idle/broken mode.
// - in broken mode, writing fails.
// 3. Reading is blocking until a value is to be read.

// NOP command
// Command = '.'
// Blocks until ear is in idle mode.
// $ echo -n -e '.' > /dev/ear0

// Turn forward command
// Command = '+'
// Parameter = N (single byte)
// Turn forward N steps. Transition to running mode then idle or broken.
// $ echo -n -e '+\x01' > /dev/ear0

// Turn backward command
// Command = '-'
// Parameter = N (single byte)
// Turn backward N steps. Transition to running mode then idle or broken.
// $ echo -n -e '-\x01' > /dev/ear0

// Move to specific position, forward.
// Command = '>'
// Parameter = P (single byte)
// May not turn at all.
// Turn forward until reaching position P mod NUM_HOLES
// If P >= NUM_HOLES, perform P div NUM_HOLES complete turns.
// If position is unknown, perform first a position detection, forward.
// $ echo -n -e '>\x00' > /dev/ear0

// Move to specific position, backward.
// Command = '<'
// Parameter = P (single byte)
// May not turn at all.
// Turn backward until reaching position P mod NUM_HOLES
// If P >= NUM_HOLES, perform P div NUM_HOLES complete turns.
// If position is unknown, perform first a position detection, backward.
// $ echo -n -e '<\x00' > /dev/ear0

// Get current position.
// Command = '?'
// Will not turn.
// Next read byte is 0-16 (position) or -1 (unknown)
// $ echo -n -e '?' > /dev/ear0 && dd if=/dev/ear0 of=/dev/stdout count=1 bs=1 status=none | hexdump -e '/1 "%d\n"'

// Get current position, performing a position detection if required (forward)
// Command = '!'
// May not turn.
// Next read byte is 0-16 (position).
// $ echo -n -e '!' > /dev/ear0 && dd if=/dev/ear0 of=/dev/stdout count=1 bs=1 status=none | hexdump -e '/1 "%d\n"'

// When a get current position command finishes, read returns -1 or 0-16.
// Otherwise, reading blocks until ear is moved by user. Then it returns 'm'.
// Any move operation clears the "moved flag". When this flag is cleared, driver
// returns the last known position (before/after move depending on when read
// is performed).

// Get position commands also overwrite this "moved flag".

static void move_forward(struct tagtagtagear_data *priv, unsigned char arg) {
    int position = get_idle_position(priv);
    priv->read_result = position;
    transition_to_running(priv, position, arg);
}

static void move_backward(struct tagtagtagear_data *priv, unsigned char arg) {
    int position = get_idle_position(priv);
    priv->read_result = position;
    transition_to_running(priv, position, -arg);
}

// The argument of '>' and '<' is a position (arg % NUM_HOLES) and a number of
// extra complete turns (arg / NUM_HOLES).
static void goto_forward(struct tagtagtagear_data *priv, unsigned char arg) {
    int position = get_idle_position(priv);
    int target = arg % NUM_HOLES;
    int turns = arg / NUM_HOLES;
    priv->read_result = position;
    if (position == -1) {
        transition_to_detecting(priv, goto_position, 1, target, turns);
    } else {
        // Always transition to running: if we overran, we will return.
        int delta = target - position;
        if (delta < 0) {
            delta += NUM_HOLES;
        }
        transition_to_running(priv, position, delta + turns * NUM_HOLES);
    }
}

static void goto_backward(struct tagtagtagear_data *priv, unsigned char arg) {
    int position = get_idle_position(priv);
    int target = arg % NUM_HOLES;
    int turns = arg / NUM_HOLES;
    priv->read_result = position;
    if (position == -1) {
        transition_to_detecting(priv, goto_position, -1, target, turns);
    } else {
        int delta = target - position;
        if (delta > 0) {
            delta -= NUM_HOLES;
        }
        transition_to_running(priv, position, delta - turns * NUM_HOLES);
    }
}

static void get_position(struct tagtagtagear_data *priv, int run_detection) {
    int position = get_idle_position(priv);
    if (position == -1) {
        if (run_detection) {
            transition_to_detecting(priv, read_position, 1, 0, 0);
        } else {
            priv->read_result_available = 1;
            priv->read_result = -1;
            wake_up_interruptible(&priv->read_wq);
        }
    } else {
        priv->read_result_available = 1;
        priv->read_result = priv->state.idle.position;
        wake_up_interruptible(&priv->read_wq);
    }
}

static int ear_open(struct inode *inode, struct file *file) {
    struct tagtagtagear_data *ear_data;
    unsigned long flags;
    int result = 0;
    ear_data = container_of(inode->i_cdev, struct tagtagtagear_data, cdev);
    file->private_data = ear_data;

    spin_lock_irqsave(&ear_data->lock, flags);
    if (ear_data->opened) {
        result = -EBUSY;
    } else {
        ear_data->opened = true;
        ear_data->pending_command = 0;
    }
    spin_unlock_irqrestore(&ear_data->lock, flags);
    return result;
}

static int ear_release(struct inode *inode, struct file *file) {
    struct tagtagtagear_data *ear_data;
    unsigned long flags;
    ear_data = container_of(inode->i_cdev, struct tagtagtagear_data, cdev);
    spin_lock_irqsave(&ear_data->lock, flags);
    // A command half written by this client must not take the first byte
    // of the next one as its parameter.
    ear_data->pending_command = 0;
    ear_data->opened = false;
    spin_unlock_irqrestore(&ear_data->lock, flags);
    return 0;
}

static ssize_t ear_read(struct file *file, char __user *buffer, size_t len, loff_t *offset) {
    struct tagtagtagear_data *priv = (struct tagtagtagear_data *) file->private_data;
    unsigned long flags;
    char result;
    if (len == 0) {
        return 0;
    }
    for (;;) {
        bool broken;
        spin_lock_irqsave(&priv->lock, flags);
        if (priv->read_result_available) {
            // Taken and cleared at once: an 'm' published meanwhile by the
            // interrupt is not lost.
            result = priv->read_result;
            priv->read_result_available = 0;
            spin_unlock_irqrestore(&priv->lock, flags);
            break;
        }
        broken = priv->state_e == broken;
        spin_unlock_irqrestore(&priv->lock, flags);
        if (broken) {
            return 0;  // end of file
        }
        if (file->f_flags & O_NONBLOCK) {
            return -EAGAIN;
        }
        if (wait_event_interruptible(priv->read_wq, READ_ONCE(priv->read_result_available) || READ_ONCE(priv->state_e) == broken)) {
            return -ERESTARTSYS;
        }
    }
    if (copy_to_user(buffer, &result, 1)) {
        return -EFAULT;
    }
    return 1;
}

static bool takes_parameter(char command) {
    return command == '+' || command == '-' || command == '>' || command == '<';
}

// Runs a command, with the lock held and the ear idle.
static int run_command(struct tagtagtagear_data *priv, char command, unsigned char parameter) {
    switch (command) {
        case '.':
            // NOP.
            return 0;

        case '+':
            move_forward(priv, parameter);
            return 0;

        case '-':
            move_backward(priv, parameter);
            return 0;

        case '>':
            goto_forward(priv, parameter);
            return 0;

        case '<':
            goto_backward(priv, parameter);
            return 0;

        case '?':
            get_position(priv, 0);
            return 0;

        case '!':
            get_position(priv, 1);
            return 0;

        default:
            return -EINVAL;
    }
}

static ssize_t ear_write_locked(struct tagtagtagear_data *priv, struct file *file, const char __user *buffer, size_t len, loff_t *offset) {
    unsigned long flags;
    char command;
    unsigned char parameter = 0;
    size_t consumed = 1;
    int result;
    if ((file->f_flags & O_NONBLOCK) && READ_ONCE(priv->state_e) != idle && READ_ONCE(priv->state_e) != broken) {
        return -EAGAIN;
    }
    // Only the writers (serialized by write_lock) leave the idle state.
    if (wait_event_interruptible(priv->write_wq, READ_ONCE(priv->state_e) == broken || READ_ONCE(priv->state_e) == idle)) {
        return -ERESTARTSYS;
    }
    if (READ_ONCE(priv->state_e) == broken) {
        return -EIO;
    }
    // A command is one byte, or two for the commands with a parameter; the
    // parameter may come with the next write().
    if (priv->pending_command) {
        command = priv->pending_command;
        if (copy_from_user(&parameter, buffer, 1)) {
            return -EFAULT;
        }
    } else {
        if (copy_from_user(&command, buffer, 1)) {
            return -EFAULT;
        }
        if (takes_parameter(command)) {
            if (len == 1) {
                priv->pending_command = command;
                *offset += 1;
                return 1;
            }
            if (copy_from_user(&parameter, buffer + 1, 1)) {
                return -EFAULT;
            }
            consumed = 2;
        }
    }
    priv->pending_command = 0;
    spin_lock_irqsave(&priv->lock, flags);
    // Still idle unless the driver is being removed (then broken).
    result = priv->state_e == idle ? run_command(priv, command, parameter) : -EIO;
    spin_unlock_irqrestore(&priv->lock, flags);
    if (result < 0) {
        return result;
    }
    *offset += consumed;
    return consumed;
}

static ssize_t ear_write(struct file *file, const char __user *buffer, size_t len, loff_t *offset) {
    struct tagtagtagear_data *priv = (struct tagtagtagear_data *) file->private_data;
    ssize_t result;
    if (len == 0) {
        return 0;
    }
    if (mutex_lock_interruptible(&priv->write_lock)) {
        return -ERESTARTSYS;
    }
    result = ear_write_locked(priv, file, buffer, len, offset);
    mutex_unlock(&priv->write_lock);
    return result;
}

static __poll_t ear_poll(struct file *file, poll_table *wait) {
    struct tagtagtagear_data *priv = (struct tagtagtagear_data *) file->private_data;
    __poll_t mask = 0;
    unsigned long flags;

    poll_wait(file, &priv->write_wq,  wait);
    poll_wait(file, &priv->read_wq, wait);

    spin_lock_irqsave(&priv->lock, flags);
    if (priv->state_e == broken) {
        mask |= EPOLLHUP;
    } else {
        if (priv->state_e == idle) {
            mask |= EPOLLOUT | EPOLLWRNORM;
        }
        if (priv->read_result_available != 0) {
            mask |= EPOLLIN | EPOLLRDNORM;
        }
    }
    spin_unlock_irqrestore(&priv->lock, flags);
    return mask;
}

static const struct file_operations ear_fops = {
    .owner = THIS_MODULE,
    .open = ear_open,
    .read = ear_read,
    .write = ear_write,
    .release = ear_release,
    .poll = ear_poll,
};

// ========================================================================== //
// Probing, initialization and cleanup
// ========================================================================== //

static int init_ear(struct device *dev, struct tagtagtagear_data *priv, struct class *ears_class, int major, int minor, const char* encoder_name, const char* motor_name) {
    dev_t devno = MKDEV(major, minor);
    unsigned long flags;
    int err;
    int irq;

    priv->encoder_gpio = devm_gpiod_get(dev, encoder_name, GPIOD_IN);
    if (IS_ERR(priv->encoder_gpio)) {
        return dev_err_probe(dev, PTR_ERR(priv->encoder_gpio), "Failed to get 'encoder' gpio for %s\n", encoder_name);
    }

    priv->motor_gpios = devm_gpiod_get_array(dev, motor_name, GPIOD_OUT_LOW);
    if (IS_ERR(priv->motor_gpios)) {
        return dev_err_probe(dev, PTR_ERR(priv->motor_gpios), "Failed to get 'motor' gpios for %s\n", motor_name);
    }

    // Everything the file operations, the interrupt and the timer use is
    // set up before /dev/earN appears.
    spin_lock_init(&priv->lock);
    mutex_init(&priv->write_lock);
    init_waitqueue_head(&priv->read_wq);
    init_waitqueue_head(&priv->write_wq);
    timer_setup(&priv->broken_timer, tagtagtagear_broken_timer_cb, TIMER_IRQSAFE);
    priv->initialized = true;  // testing state (0): writers wait for the test

    cdev_init(&priv->cdev, &ear_fops);
    err = cdev_add(&priv->cdev, devno, 1);
    if (err) {
        dev_err(dev, "Failed to add cdev for %d: %d\n", minor, err);
        return err;
    }
    priv->cdev_added = true;

	priv->device = device_create(ears_class, dev, devno, NULL, /* no additional data */
		DEVICE_NAME "%d", minor);
	if (IS_ERR(priv->device)) {
		err = PTR_ERR(priv->device);
        priv->device = NULL;
        dev_err(dev, "Failed to create device for %d: %d\n", minor, err);
        return err;
    }

    // Request interrupts from encoder GPIOs
    irq = gpiod_to_irq(priv->encoder_gpio);
    if (irq < 0) {
        dev_err(dev, "No interrupt for %s: %d\n", encoder_name, irq);
        return irq;
    }
    err = devm_request_any_context_irq(dev, irq,
                    tagtagtagear_irq_handler, IRQF_TRIGGER_FALLING,
                    DRV_NAME, priv);
    if (err < 0) {
        dev_err(dev, "Failed to request the interrupt of %s: %d\n", encoder_name, err);
        return err;
    }
    priv->irq = irq;

    spin_lock_irqsave(&priv->lock, flags);
    transition_to_testing(priv);
    spin_unlock_irqrestore(&priv->lock, flags);

    return 0;
}

// Stops an ear for good: no interrupt, no timer, motors off, waiting
// clients woken up (they see a broken ear).
static void shutdown_ear(struct device *dev, struct tagtagtagear_data *priv) {
    unsigned long flags;
    if (priv->irq) {
        devm_free_irq(dev, priv->irq, priv);
        priv->irq = 0;
    }
    if (!priv->initialized) {
        return;
    }
    spin_lock_irqsave(&priv->lock, flags);
    priv->broken_timer_armed = false;
    stop_motors(priv);
    transition_to_broken(priv);
    spin_unlock_irqrestore(&priv->lock, flags);
    timer_shutdown_sync(&priv->broken_timer);
}

static int tagtagtagears_probe(struct platform_device *pdev) {
    struct device *dev = &pdev->dev;
    struct tagtagtagears_data *priv;
    int err;

    priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
    if (!priv)
        return -ENOMEM;

    platform_set_drvdata(pdev, priv);

    // Register device.
    err = alloc_chrdev_region(&priv->chrdev, 0, 2, DEVICE_NAME);
    if (err < 0) {
        dev_err(dev, "Failed to register character device: %d\n", err);
        tagtagtagears_remove(pdev);
        return err;
    }

	// Create device class
#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 4, 0)
	priv->ears_class = class_create(THIS_MODULE, DEVICE_NAME);
#else
	priv->ears_class = class_create(DEVICE_NAME);
#endif
	if (IS_ERR(priv->ears_class)) {
		err = PTR_ERR(priv->ears_class);
        dev_err(dev, "class_create failed: %d\n", err);
        tagtagtagears_remove(pdev);
        return err;
	}

    err = init_ear(dev, &priv->ear[0], priv->ears_class, MAJOR(priv->chrdev), MINOR(priv->chrdev), "left-encoder", "left-motor");
    if (err < 0) {
        dev_err(dev, "init_ear failed for left ear: %d\n", err);
        tagtagtagears_remove(pdev);
        return err;
    }

    err = init_ear(dev, &priv->ear[1], priv->ears_class, MAJOR(priv->chrdev), MINOR(priv->chrdev) + 1, "right-encoder", "right-motor");
    if (err < 0) {
        dev_err(dev, "init_ear failed for right ear: %d\n", err);
        tagtagtagears_remove(pdev);
        return err;
    }

    return 0;
}

#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 11, 0)
static int tagtagtagears_remove(struct platform_device *pdev) {
#else
static void tagtagtagears_remove(struct platform_device *pdev) {
#endif
    struct tagtagtagears_data *priv;
    int ix;
    priv = platform_get_drvdata(pdev);

    if (priv->chrdev) {
        if (priv->ears_class) {
            for (ix = 1; ix >= 0; ix--) {
                struct tagtagtagear_data *ear = &priv->ear[ix];
                shutdown_ear(&pdev->dev, ear);
                if (ear->device) {
                    device_destroy(priv->ears_class, MKDEV(MAJOR(priv->chrdev), MINOR(priv->chrdev) + ix));
                }
                if (ear->cdev_added) {
                    cdev_del(&ear->cdev);
                }
            }
            class_destroy(priv->ears_class);
        }
        unregister_chrdev_region(priv->chrdev, 2);
    }
#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 11, 0)
    return 0;
#endif
}

#ifdef CONFIG_OF
static const struct of_device_id tagtagtagears_ids[] = {
    { .compatible = "linux,tagtagtag-ears", },
    { }
};
MODULE_DEVICE_TABLE(of, tagtagtagears_ids);
#endif

static struct platform_driver tagtagtagears_driver = {
    .driver = {
        .name = DRV_NAME,
        .of_match_table = of_match_ptr(tagtagtagears_ids),
    },
    .probe              = tagtagtagears_probe,
    .remove             = tagtagtagears_remove,
};

module_platform_driver(tagtagtagears_driver);

MODULE_DESCRIPTION("Nabaztagtagtag ears driver");
MODULE_AUTHOR("Paul Guyot <pguyot@kallisys.net>");
MODULE_LICENSE("GPL");
