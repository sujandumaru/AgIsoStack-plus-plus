//================================================================================================
/// @file logger_tests.cpp
///
/// @brief Checks that a log statement below the log level, or with no sink set, is dropped
/// before its arguments are evaluated or formatted, and that changing the sink waits for a
/// running log call.
///
/// @copyright 2026 The Open-Agriculture Developers
//================================================================================================
#include <gtest/gtest.h>

#include "isobus/isobus/can_stack_logger.hpp"

#include <string>
#include <vector>

#if !defined CAN_STACK_DISABLE_THREADS && !defined ARDUINO
#include <chrono>
#include <future>
#endif

using namespace isobus;

#ifndef DISABLE_CAN_STACK_LOGGER

class RecordingLogger : public CANStackLogger
{
public:
	void sink_CAN_stack_log(LoggingLevel, const std::string &text) override
	{
		logged.push_back(text);
	}

	std::vector<std::string> logged;
};

class LoggerTest : public ::testing::Test
{
protected:
	void TearDown() override
	{
		// The sink and level are static, so later tests in the same process would inherit them
		CANStackLogger::set_log_level(CANStackLogger::LoggingLevel::Info);
		CANStackLogger::set_can_stack_logger_sink(nullptr);
	}

	int count_evaluation()
	{
		return ++argumentEvaluations;
	}

	RecordingLogger logger;
	int argumentEvaluations = 0;
};

TEST_F(LoggerTest, DroppedLogDoesNotEvaluateArguments)
{
	CANStackLogger::set_can_stack_logger_sink(nullptr);
	LOG_DEBUG("[Test]: %d", count_evaluation());
	EXPECT_EQ(0, argumentEvaluations);

	CANStackLogger::set_can_stack_logger_sink(&logger);
	CANStackLogger::set_log_level(CANStackLogger::LoggingLevel::Info);
	LOG_DEBUG("[Test]: %d", count_evaluation());
	EXPECT_EQ(0, argumentEvaluations);
	EXPECT_TRUE(logger.logged.empty());

	LOG_INFO("[Test]: %d", count_evaluation());
	EXPECT_EQ(1, argumentEvaluations);
	EXPECT_EQ(std::vector<std::string>{ "[Test]: 1" }, logger.logged);

	CANStackLogger::set_log_level(CANStackLogger::LoggingLevel::Debug);
	LOG_DEBUG("[Test]: %d", count_evaluation());
	EXPECT_EQ((std::vector<std::string>{ "[Test]: 1", "[Test]: 2" }), logger.logged);
}

#if !defined CAN_STACK_DISABLE_THREADS && !defined ARDUINO
class BlockingLogger : public CANStackLogger
{
public:
	void sink_CAN_stack_log(LoggingLevel, const std::string &) override
	{
		entered.set_value();
		released.wait();
	}

	std::promise<void> entered;
	std::promise<void> release;

private:
	std::future<void> released = release.get_future();
};

TEST_F(LoggerTest, ChangingTheSinkWaitsForARunningLogCall)
{
	const auto timeout = std::chrono::seconds(5);
	BlockingLogger blockingLogger;
	CANStackLogger::set_can_stack_logger_sink(&blockingLogger);

	// The destructor of a future from std::async joins its thread
	const auto logCall = std::async(std::launch::async, []() { LOG_INFO("[Test]: Blocks in the sink"); });
	EXPECT_EQ(std::future_status::ready, blockingLogger.entered.get_future().wait_for(timeout));

	const auto sinkChange = std::async(std::launch::async, &CANStackLogger::set_can_stack_logger_sink, nullptr);
	EXPECT_EQ(std::future_status::timeout, sinkChange.wait_for(std::chrono::milliseconds(100)));

	blockingLogger.release.set_value();
	EXPECT_EQ(std::future_status::ready, logCall.wait_for(timeout));
	EXPECT_EQ(std::future_status::ready, sinkChange.wait_for(timeout));
}
#endif
#endif
