//================================================================================================
/// @file mcp2515_can_interface_tests.cpp
///
/// @brief Unit tests for the MCP2515 CAN driver, against a fake chip on the SPI bus.
///
/// @copyright 2026 The Open-Agriculture Developers
//================================================================================================
#include <gtest/gtest.h>

#include "isobus/hardware_integration/mcp2515_can_interface.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <iterator>
#include <vector>

using namespace isobus;

/// @brief The registers of an MCP2515, reachable through its SPI instructions
class FakeMCP2515 : public SPIHardwarePlugin
{
public:
	void transmit(SPITransactionFrame *frame) override
	{
		const std::vector<std::uint8_t> &request = *frame->get_tx_buffer();
		std::vector<std::uint8_t> response(request.size(), 0);

		switch (request[0])
		{
			case 0x02: // Write
			{
				std::copy(request.begin() + 2, request.end(), registers.begin() + request[1]);
			}
			break;

			case 0x03: // Read
			{
				std::copy_n(registers.begin() + request[1], request.size() - 2, response.begin() + 2);
			}
			break;

			case 0x05: // Bit modify
			{
				registers[request[1]] = (registers[request[1]] & ~request[2]) | (request[3] & request[2]);
			}
			break;

			case 0xA0: // Read status
			{
				response[1] = registers[CANINTF] & 0x03;
			}
			break;

			default:
				break;
		}
		registers[CANSTAT] = registers[CANCTRL] & 0xE0; // A requested mode is active at once

		if (frame->get_is_read())
		{
			frame->get_rx_buffer() = response;
		}
	}

	bool end_transaction() override
	{
		return true;
	}

	/// @brief Puts a frame with the data bytes 1 to 8 in receive buffer 0
	/// @param[in] lengthCode The length code of the frame on the bus
	void receive_frame(std::uint8_t lengthCode)
	{
		const std::vector<std::uint8_t> frame = { 0xC2, 0x80, 0, 0, lengthCode, 1, 2, 3, 4, 5, 6, 7, 8 };
		std::copy(frame.begin(), frame.end(), registers.begin() + RXB0SIDH);
		registers[CANINTF] |= 0x01;
	}

	/// @brief Returns if receive buffer 0 still holds a frame, so the chip can't store the next one there
	/// @returns `true` if the buffer is in use, otherwise `false`
	bool is_receive_buffer_full() const
	{
		return 0 != (registers[CANINTF] & 0x01);
	}

private:
	static constexpr std::uint8_t CANSTAT = 0x0E;
	static constexpr std::uint8_t CANCTRL = 0x0F;
	static constexpr std::uint8_t CANINTF = 0x2C;
	static constexpr std::uint8_t RXB0SIDH = 0x61;

	std::array<std::uint8_t, 256> registers = {};
};

TEST(MCP2515_TESTS, LengthCodeAboveEightIsReceivedAsEightBytes)
{
	FakeMCP2515 chip;
	MCP2515CANInterface driver(&chip, 0, 0, 0);
	driver.open();
	ASSERT_TRUE(driver.get_is_valid());

	chip.receive_frame(15);
	CANMessageFrame frame = {};
	ASSERT_TRUE(driver.read_frame(frame));

	EXPECT_EQ(0x614u, frame.identifier);
	EXPECT_EQ(8, frame.dataLength);
	EXPECT_EQ(std::vector<std::uint8_t>({ 1, 2, 3, 4, 5, 6, 7, 8 }), std::vector<std::uint8_t>(std::begin(frame.data), std::end(frame.data)));
}

TEST(MCP2515_TESTS, LengthCodeAboveEightReleasesTheReceiveBuffer)
{
	FakeMCP2515 chip;
	MCP2515CANInterface driver(&chip, 0, 0, 0);
	driver.open();
	ASSERT_TRUE(driver.get_is_valid());

	chip.receive_frame(9);
	CANMessageFrame frame = {};
	driver.read_frame(frame);

	EXPECT_FALSE(chip.is_receive_buffer_full());
}
