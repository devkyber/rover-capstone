import Darwin
import Foundation
import IOKit

/// Use from one thread. No background retransmits or modem-line resets.
final class SerialLink {
    private var fd: Int32 = -1
    private var partial: [UInt8] = []
    private var discard = false
    private var chunk = [UInt8](repeating: 0, count: 2048)
    private static let maxBytes = 1024
    var isOpen: Bool { fd >= 0 }

    init() {}
    deinit { close() }

    static func ports() -> [String] {
        var it: io_iterator_t = 0
        guard let matching = IOServiceMatching("IOSerialBSDClient"),
              IOServiceGetMatchingServices(0, matching, &it) == KERN_SUCCESS else { return [] }
        defer { IOObjectRelease(it) }
        let parents = IOOptionBits(kIORegistryIterateRecursively | kIORegistryIterateParents)
        var result = Set<String>()
        while true {
            let entry = IOIteratorNext(it)
            guard entry != 0 else { break }
            defer { IOObjectRelease(entry) }
            func usbID(_ key: String) -> Int? {
                let value = IORegistryEntrySearchCFProperty(entry, kIOServicePlane, key as CFString, nil, parents)
                return (value as? NSNumber)?.intValue
            }
            guard let path = IORegistryEntryCreateCFProperty(entry, "IOCalloutDevice" as CFString,
                                                             nil, 0)?.takeRetainedValue() as? String,
                  path.hasPrefix("/dev/cu.usbmodem"), usbID("idVendor") == 0x303a,
                  usbID("idProduct") == 0x1001 else { continue }
            result.insert(path)
        }
        return result.sorted()
    }

    private func failure(_ code: Int32) -> Error {
        POSIXError(POSIXErrorCode(rawValue: code) ?? .EIO)
    }

    func connect(_ path: String) throws {
        guard !isOpen else { throw failure(EBUSY) }
        guard Self.ports().contains(path) else { throw failure(ENODEV) }
        let handle = Darwin.open(path, O_RDWR | O_NONBLOCK | O_NOCTTY | O_CLOEXEC)
        guard handle >= 0 else { throw failure(errno) }
        do {
            guard ioctl(handle, TIOCEXCL) == 0 else { throw failure(errno) }
            var t = termios()
            guard tcgetattr(handle, &t) == 0 else { throw failure(errno) }
            cfmakeraw(&t)
            t.c_cflag = tcflag_t(CLOCAL | CREAD | CS8)
            withUnsafeMutableBytes(of: &t.c_cc) { bytes in
                bytes[Int(VMIN)] = 1
                bytes[Int(VTIME)] = 0
            }
            guard cfsetspeed(&t, speed_t(B115200)) == 0,
                  tcsetattr(handle, TCSANOW, &t) == 0,
                  tcflush(handle, TCIFLUSH) == 0 else { throw failure(errno) }
            fd = handle
        } catch {
            _ = Darwin.close(handle)
            throw error
        }
    }

    func close() {
        if isOpen { _ = Darwin.close(fd) }
        fd = -1
        partial.removeAll(keepingCapacity: true)
        discard = false
    }

    func send(_ line: String) throws {
        guard isOpen else { throw failure(ENOTCONN) }
        guard !line.isEmpty, line.utf8.count <= Self.maxBytes,
              line.utf8.allSatisfy({ $0 >= 32 && $0 <= 126 }) else { throw failure(EINVAL) }
        let bytes = Array(line.utf8) + [UInt8(10)]
        let written = bytes.withUnsafeBytes { Darwin.write(fd, $0.baseAddress, $0.count) }
        guard written == bytes.count else {
            // A partial command must never be followed by a second command on this stream.
            let error = failure(written < 0 ? errno : EIO)
            close()
            throw error
        }
    }

    func readLines() throws -> [String] {
        guard isOpen else { throw failure(ENOTCONN) }
        var lines: [String] = []
        // Bound time spent draining even if the device floods the GUI.
        for _ in 0..<4 {
            let n = chunk.withUnsafeMutableBytes { Darwin.read(fd, $0.baseAddress, $0.count) }
            if n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) { break }
            guard n > 0 else {
                let error = failure(n == 0 ? ENODEV : errno)
                close()
                throw error
            }
            for byte in chunk.prefix(n) {
                if byte == 10 {
                    if partial.last == 13 { partial.removeLast() }
                    if !discard && !partial.isEmpty { lines.append(String(decoding: partial, as: UTF8.self)) }
                    partial.removeAll(keepingCapacity: true)
                    discard = false
                } else if !discard {
                    if partial.last == 13 || partial.count >= Self.maxBytes || (byte != 13 && !(32...126).contains(byte)) {
                        discard = true
                    } else {
                        partial.append(byte)
                    }
                }
            }
            if n < chunk.count { break }
        }
        return lines
    }
}
