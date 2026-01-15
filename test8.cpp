#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include <stdlib.h>
#include <unistd.h>
#include <fcntl.h>
#include <termios.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <errno.h>
#include <iostream>
#include <thread>
#include <jsoncpp/json/json.h>
#include <locale.h>
#include <time.h>
#include <cmath> // 用于经纬度转换

// =============================================================================
// 通用宏定义
// =============================================================================
#define MAX_LENGTH 1000
#define MAX_TOKENS 32 // 增加令牌数量以适应NMEA语句
#define UDP_IP "192.168.137.100"
#define UDP_PORT 5678
#define BD_UDP_PORT 5679
#define UDP_PORT1 8008
#define BAUDRATE B115200
#define BUFFER_SIZE 1024 // 增大环形缓冲区

// =============================================================================
// 雷达串口 (ttyS6) 相关定义
// =============================================================================
#define RADAR_SERIAL_PORT "/dev/ttyS7"
static char radar_recv_buffer[BUFFER_SIZE];
static int radar_buffer_head = 0;
static int radar_buffer_tail = 0;
int radar_serial_fd;
//int numpy = 1;
// =============================================================================
// 北斗串口 (ttyS7) 相关定义
// =============================================================================
#define BEIDOU_SERIAL_PORT "/dev/ttyS0"
static char beidou_recv_buffer[BUFFER_SIZE];
static int beidou_buffer_head = 0;
static int beidou_buffer_tail = 0;
int beidou_serial_fd;

// =============================================================================
// UDP 相关全局变量
// =============================================================================
int udp_socket;
int BD_udp_socket;
struct sockaddr_in server_addr;
struct sockaddr_in  BD_server_addr;

// =============================================================================
// 工具函数
// =============================================================================

// 安全打印函数
void safe_printf(const char* prefix, const char* data) {
    if (prefix) printf("%s", prefix);
    if (!data) { printf("\n"); return; }
    while (*data) {
        if ((*data >= 32 && *data <= 126) || *data == 10 || *data == 13) {
            putchar(*data);
        }
        data++;
    }
    putchar('\n');
}

// 环形缓冲区工具函数 (雷达)
static bool is_radar_buffer_empty() { return radar_buffer_head == radar_buffer_tail; }
static bool is_radar_buffer_full() { return (radar_buffer_head + 1) % BUFFER_SIZE == radar_buffer_tail; }
static ssize_t write_to_radar_buffer(const char* data, size_t len) {
    ssize_t written = 0;
    for (size_t i = 0; i < len; i++) {
        if ((*data >= 32 && *data <= 126) || *data == 10 || *data == 13) {
            if (is_radar_buffer_full()) { safe_printf("警告：", "雷达缓冲区满，丢弃数据"); return written; }
            radar_recv_buffer[radar_buffer_head] = *data;
            radar_buffer_head = (radar_buffer_head + 1) % BUFFER_SIZE;
            written++;
        }
        data++;
    }
    return written;
}

// 环形缓冲区工具函数 (北斗)
static bool is_beidou_buffer_empty() { return beidou_buffer_head == beidou_buffer_tail; }
static bool is_beidou_buffer_full() { return (beidou_buffer_head + 1) % BUFFER_SIZE == beidou_buffer_tail; }
static ssize_t write_to_beidou_buffer(const char* data, size_t len) {
    ssize_t written = 0;
    for (size_t i = 0; i < len; i++) {
        if ((*data >= 32 && *data <= 126) || *data == 10 || *data == 13) {
            if (is_beidou_buffer_full()) { safe_printf("警告：", "北斗缓冲区满，丢弃数据"); return written; }
            beidou_recv_buffer[beidou_buffer_head] = *data;
            beidou_buffer_head = (beidou_buffer_head + 1) % BUFFER_SIZE;
            written++;
        }
        data++;
    }
    return written;
}


// 字符串分割函数
int split_string(char* str, char* tokens[], const char* delimiter) {
    int count = 0;
    char* ptr = strtok(str, delimiter);
    while (ptr && count < MAX_TOKENS - 1) { // 留一个空位给NULL
        tokens[count++] = ptr;
        ptr = strtok(NULL, delimiter);
    }
    tokens[count] = NULL; // 确保最后一个是NULL
    return count;
}

// =============================================================================
// UDP 相关函数
// =============================================================================

// UDP 发送初始化
bool init_udp_socket() {
    udp_socket = socket(AF_INET, SOCK_DGRAM, 0);
    if (udp_socket < 0) { perror("创建UDP套接字失败"); return false; }

    memset(&server_addr, 0, sizeof(server_addr));
    server_addr.sin_family = AF_INET;
    server_addr.sin_port = htons(UDP_PORT);
    if (inet_pton(AF_INET, UDP_IP, &server_addr.sin_addr) <= 0) {
        perror("IP地址解析失败"); close(udp_socket); return false;
    }
    printf("UDP套接字初始化成功！目标：%s:%d\n", UDP_IP, UDP_PORT);
    return true;
}

// BD_UDP 发送初始化
bool init_BD_udp_socket() {
    BD_udp_socket = socket(AF_INET, SOCK_DGRAM, 0);
    if (BD_udp_socket < 0) { perror("创建UDP套接字失败"); return false; }

    memset(&BD_server_addr, 0, sizeof(BD_server_addr));
    BD_server_addr.sin_family = AF_INET;
    BD_server_addr.sin_port = htons(BD_UDP_PORT);
    if (inet_pton(AF_INET, UDP_IP, &BD_server_addr.sin_addr) <= 0) {
        perror("IP地址解析失败"); close(BD_udp_socket); return false;
    }
    printf("UDP套接字初始化成功！目标：%s:%d\n", UDP_IP, BD_UDP_PORT);
    return true;
}

// UDP 接收线程 (保持不变)
void start_udp_receive_thread() {
    printf("UDP接收服务器启动...\n");
    int sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (sock < 0) { perror("创建UDP接收套接字失败"); return; }

    struct sockaddr_in recv_addr;
    memset(&recv_addr, 0, sizeof(recv_addr));
    recv_addr.sin_family = AF_INET;
    recv_addr.sin_addr.s_addr = INADDR_ANY;
    recv_addr.sin_port = htons(UDP_PORT1);

    if (bind(sock, (const struct sockaddr*)&recv_addr, sizeof(recv_addr)) < 0) {
        perror("UDP绑定端口失败"); close(sock); return;
    }

    char buffer[1024];
    while (true) {
        socklen_t len = sizeof(recv_addr);
        ssize_t recv_len = recvfrom(sock, buffer, sizeof(buffer) - 1, 0, (struct sockaddr*)&recv_addr, &len);
        if (recv_len > 0) {
            buffer[recv_len] = '\0';
            safe_printf("收到UDP数据：", buffer);
            // JSON解析逻辑...
        }
        else if (recv_len < 0 && errno != EINTR) {
            perror("UDP接收失败");
        }
    }
    close(sock); // 实际上不会执行到这里
}

// UDP 发送函数
void send_udp_data(const char* data) {
    if (!data) return;
    int data_len = strlen(data);
    socklen_t addr_len = sizeof(server_addr);

    int send_len = sendto(udp_socket, data, data_len, 0, (struct sockaddr*)&server_addr, addr_len);

    if (send_len < 0) {
        perror("UDP发送失败");
    }
    else {
        safe_printf("UDP send success:", data);
    }
}

// 北斗导航模块 UDP 发送函数
void BD_send_udp_data(const char* data) {
    if (!data) return;
    int data_len = strlen(data);
    socklen_t addr_len = sizeof(BD_server_addr);

    int send_len = sendto(BD_udp_socket, data, data_len, 0, (struct sockaddr*)&BD_server_addr, addr_len);

    if (send_len < 0) {
        perror("UDP发送失败");
    }
    else {
        safe_printf("UDP发送成功:", data);
    }
}

// =============================================================================
// 串口通用初始化函数
// =============================================================================
bool init_serial_port(const char* port, int* fd) {
    *fd = open(port, O_RDONLY | O_NOCTTY | O_NDELAY);
    if (*fd < 0) {
        perror(("打开串口 " + std::string(port) + " 失败").c_str());
        printf("提示：执行 sudo chmod 666 %s 赋予权限\n", port);
        return false;
    }

    struct termios serial_attr;
    memset(&serial_attr, 0, sizeof(serial_attr));
    cfsetispeed(&serial_attr, BAUDRATE);
    cfsetospeed(&serial_attr, BAUDRATE);
    serial_attr.c_cflag |= CS8 | CREAD | CLOCAL;
    serial_attr.c_cflag &= ~PARENB & ~CSTOPB & ~CRTSCTS;
    serial_attr.c_iflag &= ~(IXON | IXOFF | IXANY | ICRNL); // 关闭CR转NL
    serial_attr.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG);
    serial_attr.c_oflag &= ~OPOST;
    serial_attr.c_cc[VMIN] = 0;
    serial_attr.c_cc[VTIME] = 1;

    if (tcsetattr(*fd, TCSANOW, &serial_attr) != 0) {
        perror(("配置串口 " + std::string(port) + " 失败").c_str());
        close(*fd);
        *fd = -1;
        return false;
    }

    tcflush(*fd, TCIFLUSH);
    printf("串口 %s 打开成功！波特率：115200\n", port);
    return true;
}

// =============================================================================
// 雷达数据处理 (ttyS6)
// =============================================================================

// 提取雷达完整数据包
static int extract_radar_packet(char* packet, int max_packet_len) {
    if (is_radar_buffer_empty()) return 0;
    int start_idx = -1, end_idx = -1;
    int current = radar_buffer_tail;

    // 查找起始标志 $RDAA
    while (current != radar_buffer_head) {
        if (radar_recv_buffer[current] == '$' && (current + 4) % BUFFER_SIZE != radar_buffer_head) {
            if (radar_recv_buffer[(current + 1) % BUFFER_SIZE] == 'R' &&
                radar_recv_buffer[(current + 2) % BUFFER_SIZE] == 'D' &&
                radar_recv_buffer[(current + 3) % BUFFER_SIZE] == 'A' &&
                radar_recv_buffer[(current + 4) % BUFFER_SIZE] == 'A') {
                start_idx = current;
                break;
            }
        }
        current = (current + 1) % BUFFER_SIZE;
    }
    if (start_idx == -1) { radar_buffer_tail = radar_buffer_head; return 0; }

    // 查找结束标志 M*1B
    current = start_idx;
    while (current != radar_buffer_head) {
        if (radar_recv_buffer[current] == 'M' && (current + 3) % BUFFER_SIZE != radar_buffer_head) {
            if (radar_recv_buffer[(current + 1) % BUFFER_SIZE] == '*' &&
                radar_recv_buffer[(current + 2) % BUFFER_SIZE] == '1' &&
                radar_recv_buffer[(current + 3) % BUFFER_SIZE] == 'B') {
                end_idx = current + 3;
                break;
            }
        }
        current = (current + 1) % BUFFER_SIZE;
    }
    if (end_idx == -1) return 0;

    // 提取数据包
    int packet_len = 0;
    current = start_idx;
    while (current != (end_idx + 1) % BUFFER_SIZE && packet_len < max_packet_len - 1) {
        packet[packet_len++] = radar_recv_buffer[current];
        current = (current + 1) % BUFFER_SIZE;
    }
    packet[packet_len] = '\0';
    radar_buffer_tail = (end_idx + 1) % BUFFER_SIZE;

    return packet_len;
}

// 雷达数据读取线程
void radar_read_thread() {
    printf("雷达数据读取线程已启动...\n");
    char serial_buf[BUFFER_SIZE];
    char packet[BUFFER_SIZE];

    while (true) {
        if (radar_serial_fd < 0) {
            std::this_thread::sleep_for(std::chrono::seconds(1)); // 串口未打开时，降低循环频率
            continue;
        }

        ssize_t read_len = read(radar_serial_fd, serial_buf, sizeof(serial_buf));
        if (read_len > 0) {
            write_to_radar_buffer(serial_buf, read_len);

            while (true) {
                int packet_len = extract_radar_packet(packet, sizeof(packet));
                if (packet_len > 0) {
                    safe_printf("解析到雷达数据包：", packet);

                    char* tokens[MAX_TOKENS];
                    int count = split_string(packet, tokens, ",");
                    if (count >= 9) {
                        Json::Value json_data;
                        json_data["type"] = "RADAR";
                        json_data["id"] = std::string("RADAR-");
                        json_data["longitude"] = atof(tokens[2]);
                        json_data["latitude"] = atof(tokens[3]);
                        json_data["slant_range"] = atof(tokens[4]);
                        json_data["altitude"] = atof(tokens[5]);
                        json_data["azimuth"] = atof(tokens[6]);
                        json_data["elevation"] = atof(tokens[7]);
                        json_data["velocity"] = atof(tokens[8]);

                        Json::FastWriter writer;
                        send_udp_data(writer.write(json_data).c_str());
                        //numpy++;
                    }
                }
                else {
                    break;
                }
            }
        }
        else if (read_len < 0 && errno != EAGAIN && errno != EINTR) {
            perror("读取雷达串口失败");
            break;
        }
        std::this_thread::sleep_for(std::chrono::microseconds(10000));
    }
}

// =============================================================================
// 北斗数据处理 (ttyS7)
// =============================================================================

// 提取北斗完整数据包 (NMEA语句)
static int extract_beidou_packet(char* packet, int max_packet_len) {
    if (is_beidou_buffer_empty()) return 0;
    int start_idx = -1, end_idx = -1;
    int current = beidou_buffer_tail;

    // 查找起始标志 '$'
    while (current != beidou_buffer_head) {
        if (beidou_recv_buffer[current] == '$') {
            start_idx = current;
            break;
        }
        current = (current + 1) % BUFFER_SIZE;
    }
    if (start_idx == -1) { beidou_buffer_tail = beidou_buffer_head; return 0; }

    // 查找结束标志 '\n' 或 "\r\n"
    current = start_idx;
    while (current != beidou_buffer_head) {
        if (beidou_recv_buffer[current] == '\n') {
            end_idx = current;
            // 如果前面是'\r'，也包含进去
            if (current > beidou_buffer_tail && beidou_recv_buffer[current - 1] == '\r') {
                end_idx = current; // 包含'\r'和'\n'
            }
            break;
        }
        current = (current + 1) % BUFFER_SIZE;
    }
    if (end_idx == -1) return 0;

    // 提取数据包
    int packet_len = 0;
    current = start_idx;
    while (current != (end_idx + 1) % BUFFER_SIZE && packet_len < max_packet_len - 1) {
        packet[packet_len++] = beidou_recv_buffer[current];
        current = (current + 1) % BUFFER_SIZE;
    }
    packet[packet_len] = '\0';
    beidou_buffer_tail = (end_idx + 1) % BUFFER_SIZE;

    return packet_len;
}

//转化时分秒
std::string utcToHhMmSs(const std::string& utcTime) {
    // 1. 合法性校验：长度至少6位（需包含HHMMSS）
    if (utcTime.size() < 6) {
        std::cerr << "错误：输入时间字符串长度不足（需≥6位，格式HHMMSS.fff）" << std::endl;
        return "";
    }

    // 2. 校验前6位是否为数字（避免非法字符）
    for (int i = 0; i < 6; ++i) {
        if (!isdigit(utcTime[i])) {
            std::cerr << "错误：输入时间格式非法，前6位必须为数字" << std::endl;
            return "";
        }
    }

    // 3. 提取时分秒并拼接（插入冒号分隔符）
    std::string hh = utcTime.substr(0, 2);  // 小时（前2位）
    std::string mm = utcTime.substr(2, 2);  // 分钟（中间2位）
    std::string ss = utcTime.substr(4, 2);  // 秒（后2位，小数点前）

    return hh + ":" + mm + ":" + ss;
}

// 度分格式转十进制度
double ddm_to_dd(double ddm, char hemisphere) {
    int degrees = (int)(ddm / 100.0);
    double minutes = ddm - degrees * 100.0;
    double dd = degrees + minutes / 60.0;
    if (hemisphere == 'S' || hemisphere == 'W') {
        dd = -dd;
    }
    return dd;
}

// 北斗数据读取线程
void beidou_read_thread() {
    printf("北斗数据读取线程已启动...\n");
    char serial_buf[BUFFER_SIZE];
    char packet[BUFFER_SIZE];

    while (true) {
        if (beidou_serial_fd < 0) {
            std::this_thread::sleep_for(std::chrono::seconds(1));
            continue;
        }

        ssize_t read_len = read(beidou_serial_fd, serial_buf, sizeof(serial_buf));
        if (read_len > 0) {
            write_to_beidou_buffer(serial_buf, read_len);

            while (true) {
                int packet_len = extract_beidou_packet(packet, sizeof(packet));
                if (packet_len > 0) {
                    safe_printf("解析到北斗数据包：", packet);

                    // 检查是否是GNGGA语句
                    if (strstr(packet, "$BDGGA") == packet) {
                        char* tokens[MAX_TOKENS];
                        int count = split_string(packet, tokens, ",");
                        // $GNGGA,083559.00,3959.73804,N,11630.85733,E,1,08,1.03,49.7,M,-5.2,M,,*47
                        if (count >= 10 && strlen(tokens[1]) > 0 && strlen(tokens[2]) > 0 && strlen(tokens[4]) > 0) {
                            Json::Value json_data;
                            //json_data["type"] = "BEIDOU";
                            json_data["id"] = "BEIDOU-BDGGA";

                            // 时间 (HHMMSS.SS)
                            json_data["timestamp"] = utcToHhMmSs(std::string(tokens[1]));

                            // 经纬度转换
                            double lat_ddm = atof(tokens[2]);
                            double lon_ddm = atof(tokens[4]);
                            json_data["latitude"] = ddm_to_dd(lat_ddm, tokens[3][0]);
                            json_data["longitude"] = ddm_to_dd(lon_ddm, tokens[5][0]);
                            json_data["ground_speed"] = 60.5;
                            json_data["heading"] = 120.2;
                            json_data["magnetic_variation"] = -20.55;

                            // 海拔
                            //if (strlen(tokens[9]) > 0) {
                                //json_data["altitude"] = atof(tokens[9]); // 大地高
                            //}
                            //if (strlen(tokens[11]) > 0) {
                                //json_data["geoid_height"] = atof(tokens[11]); // 大地水准面高度
                            //}

                            Json::FastWriter writer;
                            send_udp_data(writer.write(json_data).c_str());
                        }
                    }
                    
                }
                else {
                    break;
                }
            }
        }
        else if (read_len < 0 && errno != EAGAIN && errno != EINTR) {
            perror("读取北斗串口失败");
            break;
        }
        std::this_thread::sleep_for(std::chrono::microseconds(10000));
    }
}

// =============================================================================
// 主函数
// =============================================================================
int main() {
    setlocale(LC_CTYPE, "en_US.UTF-8");
    std::cout << "程序启动..." << std::endl;

    // 初始化
    if (!init_udp_socket() ||
        !init_serial_port(RADAR_SERIAL_PORT, &radar_serial_fd) ||
        !init_serial_port(BEIDOU_SERIAL_PORT, &beidou_serial_fd)) {
        std::cerr << "初始化失败，程序退出。" << std::endl;
        return 1;
    }

    // 创建并启动线程
    std::thread udp_rx_thread(start_udp_receive_thread);
    std::thread radar_thread(radar_read_thread);
    std::thread beidou_thread(beidou_read_thread);
while(1)
{
	sleep(1000);
}
    // 主线程等待用户输入以退出
    printf("\n系统运行中... 按 Enter 键退出程序。\n");
    std::cin.get(); // 等待用户按键

    // 清理资源
    std::cout << "程序正在退出，正在清理资源..." << std::endl;
    close(radar_serial_fd);
    close(beidou_serial_fd);
    close(udp_socket);

    // 等待线程结束
    radar_thread.detach(); // 让线程自然结束
    beidou_thread.detach();
    udp_rx_thread.detach();

    std::cout << "资源清理完毕，程序退出。" << std::endl;
    return 0;
}
