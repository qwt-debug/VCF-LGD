#include <vcf_lgd/csv_writer.h>

#include <cerrno>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <sys/stat.h>
#include <sys/types.h>

namespace vcf_lgd
{

static bool mkdirIfNeeded(const std::string & path)
{
  if(path.empty())
  {
    return true;
  }
  struct stat st;
  if(stat(path.c_str(), &st) == 0)
  {
    return S_ISDIR(st.st_mode);
  }
  if(mkdir(path.c_str(), 0755) == 0)
  {
    return true;
  }
  return errno == EEXIST;
}

bool ensureParentDirectory(const std::string & filePath)
{
  const size_t pos = filePath.find_last_of('/');
  if(pos == std::string::npos)
  {
    return true;
  }
  const std::string dir = filePath.substr(0, pos);
  if(dir.empty())
  {
    return true;
  }

  std::string current;
  if(dir[0] == '/')
  {
    current = "/";
  }

  std::stringstream ss(dir);
  std::string item;
  while(std::getline(ss, item, '/'))
  {
    if(item.empty())
    {
      continue;
    }
    if(!current.empty() && current.back() != '/')
    {
      current += "/";
    }
    current += item;
    if(!mkdirIfNeeded(current))
    {
      return false;
    }
  }
  return true;
}

std::string csvFloat(float v)
{
  if(!std::isfinite(v))
  {
    return "nan";
  }
  std::ostringstream oss;
  oss << std::setprecision(9) << v;
  return oss.str();
}

CsvWriter::CsvWriter()
{
}

CsvWriter::~CsvWriter()
{
  flush();
}

bool CsvWriter::open(const std::string & path, const std::string & header, bool overwrite)
{
  ensureParentDirectory(path);
  stream_.open(path.c_str(), overwrite ? std::ios::out : (std::ios::out | std::ios::app));
  if(!stream_.is_open())
  {
    return false;
  }
  stream_ << header << "\n";
  return true;
}

bool CsvWriter::good() const
{
  return stream_.good();
}

void CsvWriter::writeRawLine(const std::string & line)
{
  if(stream_.is_open())
  {
    stream_ << line << "\n";
  }
}

void CsvWriter::flush()
{
  if(stream_.is_open())
  {
    stream_.flush();
  }
}

} // namespace vcf_lgd
