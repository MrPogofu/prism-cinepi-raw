#include "utils.hpp"
#include <chrono>
#include <libcamera/control_ids.h>
#include <libcamera/formats.h>
#include <sys/time.h> // Required for gettimeofday
#include <sys/file.h>
#include <fcntl.h>
#include <unistd.h>
#include <fstream>
#include <sstream>
#include <algorithm>
#include <cctype>


bool is_mounted(const char *mount_point) {
    FILE *fp = fopen("/proc/mounts", "r");
    if (fp == NULL) {
        perror("Error opening /proc/mounts");
        return false;
    }

    char *line = NULL;
    size_t len = 0;
    ssize_t read;
    bool found = false;

    while ((read = getline(&line, &len, fp)) != -1) {
        if (strstr(line, mount_point) != NULL) {
            found = true;
            break;
        }
    }

    free(line);
    fclose(fp);

    return found;
}

bool disk_mounted(RawOptions const *options){
	return fs::exists(fs::path(options->mediaDest)) && is_mounted(options->mediaDest.c_str());
}

/* ── Reel / clip numbering ────────────────────────────────────────────────
 *
 * Takes are named like a cinema camera's: A001C012_261103_1430_cam0
 *   A       camera letter (--cam-letter)
 *   001     reel: goes up on the first take of a new day or on another drive
 *   C012    clip within the reel
 *   261103  date, YYMMDD
 *   1430    time the take started, HHMM
 *
 * The counter has to outlive cinepi-raw (the old names were kept unique by
 * their time stamp, the new ones are not), so it lives in a small state file
 * in $HOME. The drive is scanned too, so a lost state file or a card shot on
 * before can never hand out a name that is already taken.
 */
namespace {

struct ReelState {
    int         reel = 0;
    int         clip = 0;
    std::string date;          // YYMMDD of the last take
    std::string hhmm;          // and its start time
    std::string disk;          // filesystem UUID of the last take's drive
    std::string port;          // camera port that allocated it
    long long   t = 0;         // when, unix seconds
};

std::string reel_state_path()
{
    const char *home = getenv("HOME");
    return std::string(home && *home ? home : "/home/pi") + "/.cinepi_reel";
}

/* Filesystem UUID of the drive mounted at *mount*, or the device name when
 * it has none. Changes when a different drive is plugged in. */
std::string disk_id(std::string mount)
{
    while (mount.size() > 1 && mount.back() == '/')
        mount.pop_back();

    std::ifstream mounts("/proc/mounts");
    std::string line, device;
    while (std::getline(mounts, line)) {
        std::istringstream ss(line);
        std::string dev, mnt;
        if (ss >> dev >> mnt && mnt == mount)
            device = dev;
    }
    if (device.empty())
        return "";

    std::error_code ec;
    fs::path real = fs::canonical(device, ec);
    if (ec)
        return device;
    for (auto const &e : fs::directory_iterator("/dev/disk/by-uuid", ec)) {
        std::error_code ec2;
        if (fs::canonical(e.path(), ec2) == real)
            return e.path().filename().string();
    }
    return real.filename().string();
}

/* "A001C012_..." -> reel 1, clip 12 for letter A; false for anything else. */
bool parse_take(const std::string &name, char letter, int &reel, int &clip)
{
    if (name.size() < 9 || name[0] != letter || name[4] != 'C' || name[8] != '_')
        return false;
    for (int i : {1, 2, 3, 5, 6, 7})
        if (!isdigit(static_cast<unsigned char>(name[i])))
            return false;
    reel = std::stoi(name.substr(1, 3));
    clip = std::stoi(name.substr(5, 3));
    return true;
}

void read_state(int fd, ReelState &st)
{
    std::string text;
    char buf[512];
    ssize_t n;
    lseek(fd, 0, SEEK_SET);
    while ((n = read(fd, buf, sizeof(buf))) > 0)
        text.append(buf, n);

    std::istringstream ss(text);
    std::string line;
    while (std::getline(ss, line)) {
        auto eq = line.find('=');
        if (eq == std::string::npos)
            continue;
        std::string k = line.substr(0, eq), v = line.substr(eq + 1);
        try {
            if (k == "reel") st.reel = std::stoi(v);
            else if (k == "clip") st.clip = std::stoi(v);
            else if (k == "date") st.date = v;
            else if (k == "hhmm") st.hhmm = v;
            else if (k == "disk") st.disk = v;
            else if (k == "port") st.port = v;
            else if (k == "t") st.t = std::stoll(v);
        } catch (...) {}
    }
}

void write_state(int fd, const ReelState &st)
{
    std::string text = "reel=" + std::to_string(st.reel) + "\nclip=" + std::to_string(st.clip) +
                       "\ndate=" + st.date + "\nhhmm=" + st.hhmm + "\ndisk=" + st.disk + "\nport=" + st.port +
                       "\nt=" + std::to_string(st.t) + "\n";
    if (ftruncate(fd, 0) == 0 && pwrite(fd, text.data(), text.size(), 0) == (ssize_t)text.size())
        fsync(fd);
}

} // namespace

void generate_filename(RawOptions *options, unsigned int /*clip_number*/,
                       const libcamera::ControlList & /*metadata*/)
{
    const char letter = options->camLetter;
    const std::string port = options->camPort.empty() ? "camX" : options->camPort;

    std::time_t now = std::time(nullptr);
    char date[16], hhmm[8];
    std::strftime(date, sizeof(date), "%y%m%d", std::localtime(&now));
    std::strftime(hhmm, sizeof(hhmm), "%H%M", std::localtime(&now));
    std::string take_time = hhmm;
    const std::string disk = disk_id(options->mediaDest);

    /* One camera at a time: the second sensor of a dual rig runs its own
     * cinepi-raw and allocates at the same moment. */
    int fd = open(reel_state_path().c_str(), O_RDWR | O_CREAT, 0644);
    if (fd >= 0)
        flock(fd, LOCK_EX);

    ReelState st;
    if (fd >= 0)
        read_state(fd, st);

    int reel, clip;
    if (st.reel > 0 && st.port != port && now - st.t <= 3 && st.date == date && st.disk == disk) {
        /* The other sensor just opened this take: same reel and clip, its
         * own _camN folder. Its time too, should the minute have ticked
         * over in between. */
        reel = st.reel;
        clip = st.clip;
        if (!st.hhmm.empty())
            take_time = st.hhmm;
    } else {
        int disk_reel = 0, disk_clip = 0;
        std::error_code ec;
        for (auto const &e : fs::directory_iterator(options->mediaDest, ec)) {
            int r, c;
            if (parse_take(e.path().filename().string(), letter, r, c)) {
                disk_reel = std::max(disk_reel, r);
                if (r == st.reel)
                    disk_clip = std::max(disk_clip, c);
            }
        }

        if (st.reel == 0 || st.date != date || st.disk != disk) {
            reel = std::max(st.reel, disk_reel) + 1;
            clip = 1;
        } else {
            reel = st.reel;
            clip = std::max(st.clip, disk_clip) + 1;
        }
        if (clip > 999) {
            reel++;
            clip = 1;
        }
        if (reel > 999)
            reel = 1;

        st.reel = reel;
        st.clip = clip;
        st.date = date;
        st.hhmm = take_time;
        st.disk = disk;
        st.port = port;
        st.t    = now;
        if (fd >= 0)
            write_state(fd, st);
    }
    if (fd >= 0)
        close(fd);   // drops the lock

    char filename[64];
    snprintf(filename, sizeof(filename), "%c%03dC%03d_%s_%s_%s",
             letter, reel, clip, date, take_time.c_str(), port.c_str());
    options->folder = filename;
}



bool create_clip_folder(RawOptions *options, unsigned int clip_number)
{
    if (!disk_mounted(options))
        return false;

    generate_filename(options, clip_number);

    std::string dir = options->mediaDest + "/" + options->folder;

    /* ← NEW: succeed if the folder is already there (parallel camera). */
    if (fs::exists(dir))
        return true;

    return fs::create_directories(dir);
}




bool create_stills_folder(RawOptions *options, unsigned int still_number)
{
	if(!disk_mounted(options))
		return false;
	std::string stillsPath = options->mediaDest + std::string("/stills");
	bool exists = fs::exists(fs::path(stillsPath));
	generate_filename(options, still_number);
	if(!exists){
		return fs::create_directories(options->mediaDest + std::string("/stills"));
	}
	return exists;
}


std::string getHwId() {
    std::ifstream cpuinfo("/proc/cpuinfo");
    std::string line;
    std::string serialTag = "Serial";
    
    while (std::getline(cpuinfo, line)) {
        if (line.find(serialTag) != std::string::npos) {
            std::string serial = line.substr(line.find(":") + 1);
            // Remove leading and trailing whitespace
            size_t start = serial.find_first_not_of(" \t");
            size_t end = serial.find_last_not_of(" \t");
            if (start != std::string::npos) {
                return serial.substr(start, end - start + 1);
            }
        }
    }
    cpuinfo.close();

    // Fallback to MAC address
    std::ifstream macFile("/sys/class/net/eth0/address");
    if (macFile.is_open()) {
        std::getline(macFile, line);
        macFile.close();
        return line;
    }

    return "UNKNOWN"; // As a final fallback
}