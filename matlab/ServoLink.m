classdef ServoLink < handle
    %SERVOLINK Serial link to the board, same protocol as src/frame.c.
    %   link = ServoLink("COM10");
    %   u = link.controlStep(ref, theta);

    properties (Access = private)
        port
        seq = 0
    end

    methods
        function obj = ServoLink(portName)
            obj.port = serialport(portName, 115200, 'Timeout', 0.5);
            flush(obj.port);
        end

        function controlReset(obj)
            %CONTROLRESET Clear the integral and derivative on the board.
            obj.request(5, uint8([]));
        end

        function u = controlStep(obj, ref, theta)
            %CONTROLSTEP Send angles [rad], get the motor voltage [V] back.
            payload = typecast(single([ref, theta]), 'uint8');
            u = typecast(obj.request(4, payload), 'single');
        end

        function u = controlStepQ15(obj, ref, theta)
            %CONTROLSTEPQ15 Same as controlStep, with the fixed-point controller.
            %   Scaling as in src/control_q15.h: 2 rad and 16 V full scale.
            counts = int16(round([ref, theta] / 2 * 32768));
            u = typecast(obj.request(6, typecast(counts, 'uint8')), 'int16');
            u = double(u) / 32768 * 16;
        end

        function payload = request(obj, type, payload)
            obj.seq = mod(obj.seq + 1, 256);
            write(obj.port, ServoLink.encode(type, obj.seq, payload), 'uint8');

            head = obj.readBytes(4);                  % SOF LEN TYPE SEQ
            assert(head(1) == 165, 'ServoLink:sync', 'Lost frame sync')
            rest = obj.readBytes(double(head(2)) + 2);
            payload = rest(1:end-2);
            assert(ServoLink.crc16([head(2:4), payload]) == typecast(rest(end-1:end), 'uint16'), ...
                'ServoLink:crc', 'Bad CRC from the board')
            assert(head(4) == obj.seq, 'ServoLink:seq', 'Reply has the wrong sequence number')
            assert(head(3) == bitor(type, 128), 'ServoLink:type', ...
                'Unexpected reply type 0x%02X', head(3))
        end
    end

    methods (Access = private)
        function data = readBytes(obj, count)
            data = uint8(read(obj.port, count, 'uint8'));
            assert(numel(data) == count, 'ServoLink:timeout', 'No response from the board')
        end
    end

    methods (Static)
        function frame = encode(type, seq, payload)
            body  = [uint8([numel(payload), type, seq]), uint8(payload)];
            frame = [uint8(165), body, typecast(ServoLink.crc16(body), 'uint8')];
        end

        function crc = crc16(data)
            %CRC16 CRC-16/CCITT-FALSE; "123456789" gives 0x29B1.
            crc = uint16(65535);
            for byte = uint16(data)
                crc = bitxor(crc, bitshift(byte, 8));
                for k = 1:8
                    if bitand(crc, 32768)
                        crc = bitxor(bitshift(crc, 1), 4129);
                    else
                        crc = bitshift(crc, 1);
                    end
                end
            end
        end
    end
end
